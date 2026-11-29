#!/usr/bin/env python3
"""CARLA coordinator for the phase 1 bit-event CAN engine."""

import json

import zmq

from bridge_manager import CarlaCanLockstepBridge, parse_args
from can_vehicle_signals import CONTROL_SIGNALS, TELEMETRY_MESSAGES
from can_cosim import NANOSECONDS, ReleaseSchedule, nanoseconds, step_request, step_response


class Phase1Bridge(CarlaCanLockstepBridge):
    endpoint = "tcp://127.0.0.1:5557"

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

    def receive_delivery(self, delivery, harvested_ns):
        message = self.db.get_message_by_frame_id(delivery.can_id)
        decoded = message.decode(delivery.payload)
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
        binding = CONTROL_SIGNALS.get(message.name)
        if binding:
            self.controls[binding.attribute] = binding.decode(decoded[f"{message.name}_signal"])
        if delivery.can_id in self._last_control_ns:
            self._last_control_ns[delivery.can_id] = delivery.accepted_ns

    def frame_releases(self, now_ns, target_ns):
        return self.releases.through(
            target_ns, lambda message: message.encode(self._signal_values(message))
        )

    def step(self, now_ns, target_ns):
        if now_ns != self.network_ns:
            raise ValueError("CARLA and network windows must be contiguous")
        frames = self.frame_releases(now_ns, target_ns)
        self.sync.send_string(step_request(now_ns, target_ns, frames))
        deliveries = step_response(self.sync.recv_string(), now_ns, target_ns)
        for delivery in deliveries:
            self.receive_delivery(delivery, target_ns)
        self.network_ns = target_ns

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
                self.step(tick * self.delta_ns, target)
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
    options["dbc_path"] = options.pop("dbc")
    options["manifest_path"] = options.pop("manifest")
    try:
        Phase1Bridge(**options).run(max_ticks)
    except KeyboardInterrupt:
        print("[co-sim] stopped")


if __name__ == "__main__":
    main()
