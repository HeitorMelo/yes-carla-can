#!/usr/bin/env python3
"""CARLA coordinator for the bit-event CAN simulation."""

import json
import math

import zmq
from cantools.database.errors import DecodeError

from bridge_manager import CarlaCanLockstepBridge, parse_args
from can_vehicle_signals import CONTROL_SIGNALS, TELEMETRY_MESSAGES
from can_cosim import NANOSECONDS, ReleaseSchedule, nanoseconds, window_request, window_response
from can_cosim import node_window_request, node_window_response


class ApplicationFrameError(ValueError):
    """A CAN-accepted frame that this application's DBC contract rejects."""


class CarlaOmnetBridge(CarlaCanLockstepBridge):
    endpoint = "tcp://127.0.0.1:5557"
    attack_controller = None

    def setup_sockets(self):
        self.sync.setsockopt(zmq.LINGER, 0)
        for option in (zmq.RCVTIMEO, zmq.SNDTIMEO):
            self.sync.setsockopt(option, int(self.timeout * 1000))
        self.sync.connect(self.endpoint)
        self._clock_ready = True

    def setup_timing(self):
        self.delta_ns = nanoseconds(self.delta_t)
        if self.delta_ns <= 0:
            raise ValueError("fixed delta must be at least one nanosecond")
        self.network_ns = 0
        self.releases = ReleaseSchedule(self.db.messages, self.message_producers)
        snapshot = self.world.get_snapshot()
        self.carla_origin = snapshot.timestamp.elapsed_seconds
        self.carla_frame = snapshot.frame

    def decode_delivery(self, delivery):
        try:
            message = self.db.get_message_by_frame_id(delivery.can_id)
        except KeyError:
            raise ApplicationFrameError("unknown_can_id") from None

        if len(delivery.payload) != message.length:
            raise ApplicationFrameError("payload_length_mismatch")
        try:
            decoded = message.decode(delivery.payload, decode_choices=False)
        except (DecodeError, ValueError):
            raise ApplicationFrameError("payload_decode_error") from None

        for signal in message.signals:
            value = decoded.get(signal.name)
            if value is None:  # A multiplexed signal may be inactive.
                continue
            if not math.isfinite(value):
                raise ApplicationFrameError("nonfinite_signal")
            if (signal.minimum is not None and value < signal.minimum) or (
                signal.maximum is not None and value > signal.maximum
            ):
                raise ApplicationFrameError("signal_out_of_range")
        return message, decoded

    def receive_delivery(self, delivery, harvested_ns):
        try:
            message, decoded = self.decode_delivery(delivery)
            binding = CONTROL_SIGNALS.get(message.name)
            value = None
            if binding:
                if delivery.can_id != binding.can_id:
                    raise ApplicationFrameError("control_mapping_mismatch")
                try:
                    value = binding.decode(decoded[f"{message.name}_signal"])
                except (KeyError, TypeError, ValueError):
                    raise ApplicationFrameError("invalid_control_signal") from None
                if binding.attribute in ("reverse", "hand_brake", "manual_gear_shift"):
                    if value not in (0, 1):
                        raise ApplicationFrameError("invalid_control_signal")
                    value = bool(value)
                elif binding.attribute in ("throttle", "brake", "steer"):
                    lower = -1 if binding.attribute == "steer" else 0
                    if not lower <= value <= 1:
                        raise ApplicationFrameError("invalid_control_signal")
        except ApplicationFrameError as error:
            print(
                json.dumps(
                    {
                        "type": "application_reject",
                        "reason": str(error),
                        "can_id": delivery.can_id,
                        "payload_hex": delivery.payload.hex(),
                        "accepted_ns": delivery.accepted_ns,
                        "released_ns": delivery.released_ns,
                        "harvested_ns": harvested_ns,
                        "frame_uid": delivery.uid,
                        "attempt": delivery.attempt,
                        "source": delivery.source,
                        "receiver": delivery.receiver,
                    }
                ),
                flush=True,
            )
            return False

        accepted = delivery.accepted_ns / NANOSECONDS
        if message.name in TELEMETRY_MESSAGES:
            print(
                json.dumps(
                    {
                        "type": "bus_output",
                        "sim_time": accepted,
                        "accepted_ns": delivery.accepted_ns,
                        "released_ns": delivery.released_ns,
                        "harvested_ns": harvested_ns,
                        "frame_uid": delivery.uid,
                        "attempt": delivery.attempt,
                        "message": message.name,
                        "can_id": delivery.can_id,
                        "signals": decoded,
                    }
                ),
                flush=True,
            )
        if binding:
            self.controls[binding.attribute] = value
        if binding and delivery.can_id in self._last_control_ns:
            self._last_control_ns[delivery.can_id] = delivery.accepted_ns
        return True

    def frame_releases(self, now_ns, target_ns):
        return self.releases.through(
            target_ns, lambda message: message.encode(self._signal_values(message))
        )

    def advance_network(self, now_ns, target_ns):
        if now_ns != self.network_ns:
            raise ValueError("CARLA and network windows must be contiguous")
        frames = self.frame_releases(now_ns, target_ns)
        controller = self.attack_controller
        commands = list(controller.plan_window(now_ns, target_ns)) if controller else []
        request = (
            node_window_request(now_ns, target_ns, frames, commands)
            if controller
            else window_request(now_ns, target_ns, frames)
        )
        self.sync.send_string(request)
        response = self.sync.recv_string()
        result = node_window_response(response, now_ns, target_ns, commands) if controller else None
        deliveries = result.deliveries if result else window_response(response, now_ns, target_ns)
        for delivery in deliveries:
            self.receive_delivery(delivery, target_ns)
        self.network_ns = target_ns
        if controller:
            controller.receive_result(result)

    def advance_vehicle(self, target_ns):
        frame = self.world.tick()
        snapshot = self.world.get_snapshot()
        elapsed = snapshot.timestamp.elapsed_seconds - self.carla_origin
        # CARLA stores its fixed delta as a floating-point value. Frame count
        # is exact; allow its representation error while exposing actual drift.
        tolerance = max(1e-6, target_ns / NANOSECONDS * 1e-7)
        if (
            snapshot.frame != frame
            or frame != self.carla_frame + 1
            or abs(elapsed - target_ns / NANOSECONDS) > tolerance
        ):
            raise RuntimeError("CARLA did not reach the expected synchronous boundary")
        self.carla_frame = frame
        self._apply_surviving_controls(target_ns)
        print(
            json.dumps(
                {
                    "type": "control_apply",
                    "applied_ns": target_ns,
                    "carla_frame": frame,
                    "carla_elapsed_seconds": snapshot.timestamp.elapsed_seconds,
                    "clock_error_ns": nanoseconds(elapsed) - target_ns,
                    "controls": self.controls,
                    "accepted_ns": {
                        binding.attribute: self._last_control_ns.get(binding.can_id)
                        for binding in CONTROL_SIGNALS.values()
                    },
                }
            ),
            flush=True,
        )

    def run(self, max_ticks=None):
        try:
            self.setup_carla()
            self.setup_sockets()
            self.setup_controls_window()
            self.setup_timing()
            self._apply_surviving_controls(0)
            tick = 0
            while (max_ticks is None or tick < max_ticks) and self._controls_window_open:
                self.update_controls_window()
                target = (tick + 1) * self.delta_ns
                self.advance_network(tick * self.delta_ns, target)
                self.advance_vehicle(target)
                tick += 1
                self.update_spectator()
                if tick % 50 == 0:
                    print(
                        f"[co-sim] tick={tick} sim_time={tick * self.delta_t:.2f}s controls={self.controls}",
                        flush=True,
                    )
        finally:
            self.stop_omnet()
            self.teardown()


def main():
    options = vars(parse_args())
    max_ticks = options.pop("max_ticks")
    controller_reference = options.pop("attack_controller")
    options["dbc_path"] = options.pop("dbc")
    options["manifest_path"] = options.pop("manifest")
    try:
        controller = None
        if controller_reference:
            from attack_controller import load_controller

            controller = load_controller(controller_reference)
        bridge = CarlaOmnetBridge(**options)
        bridge.attack_controller = controller
        bridge.run(max_ticks)
    except KeyboardInterrupt:
        print("[co-sim] stopped")


if __name__ == "__main__":
    main()
