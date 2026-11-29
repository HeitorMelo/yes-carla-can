#!/usr/bin/env python3
"""CARLA coordinator for the phase 1 bit-event CAN engine."""

import json

import zmq

from bridge_manager import CarlaCanLockstepBridge, parse_args
from can_vehicle_signals import CONTROL_SIGNALS, TELEMETRY_MESSAGES


class Phase1Bridge(CarlaCanLockstepBridge):
    def setup_sockets(self):
        self.sync.setsockopt(zmq.LINGER, 0)
        for option in (zmq.RCVTIMEO, zmq.SNDTIMEO):
            self.sync.setsockopt(option, int(self.timeout * 1000))
        self.sync.connect("tcp://127.0.0.1:5557")
        self._clock_ready = True

    def due_frames(self, now):
        """Release at most one current payload per due DBC message per step."""
        frames = []
        updated = []
        for message, cycle, next_due in self._schedule:
            if now + 1e-9 >= next_due:
                payload = message.encode(self._signal_values(message)).hex()
                ecu = self.message_producers[message.frame_id]
                frames.append(f"{ecu} {message.frame_id} {payload}")
                while next_due <= now + 1e-9:
                    next_due += cycle
            updated.append((message, cycle, next_due))
        self._schedule = updated
        return frames

    def receive_delivery(self, line, sim_time):
        frame_id, payload = line.split()
        can_id = int(frame_id)
        message = self.db.get_message_by_frame_id(can_id)
        decoded = message.decode(bytes.fromhex(payload))
        if message.name in TELEMETRY_MESSAGES:
            print(
                json.dumps(
                    {
                        "type": "bus_output",
                        "sim_time": sim_time,
                        "message": message.name,
                        "can_id": can_id,
                        "signals": decoded,
                    }
                ),
                flush=True,
            )
        binding = CONTROL_SIGNALS.get(message.name)
        if binding:
            self.controls[binding.attribute] = binding.decode(decoded[f"{message.name}_signal"])
        if can_id in self._last_control_time:
            self._last_control_time[can_id] = sim_time

    def step(self, now, target):
        lines = [f"STEP {round(target * 1_000_000_000)}", *self.due_frames(now)]
        self.sync.send_string("\n".join(lines))
        response = self.sync.recv_string().splitlines()
        if not response or response[0] != "OK":
            raise RuntimeError(f"Invalid step response: {response!r}")
        for line in response[1:]:
            self.receive_delivery(line, target)

    def run(self, max_ticks=None):
        try:
            self.setup_carla()
            self.setup_sockets()
            self.setup_controls_window()
            tick = 0
            while (max_ticks is None or tick < max_ticks) and self._controls_window_open:
                self.update_controls_window()
                target = (tick + 1) * self.delta_t
                self.step(tick * self.delta_t, target)
                self._apply_surviving_controls(target)
                self.world.tick()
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
