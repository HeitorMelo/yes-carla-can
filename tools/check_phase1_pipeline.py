#!/usr/bin/env python3
"""Drive the production Python/native pipeline with a deterministic CARLA world.

This checks transport, all DBC producers, release timing and causal application.
It does not claim to validate the CARLA server or vehicle physics.
"""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cantools
from bridge_manager import message_producers
from can_vehicle_signals import CONTROL_IDS, CONTROL_SIGNALS
from phase1_bridge import Phase1Bridge
from check_can_cosim import protocol_outcomes, simulator


class Vehicle:
    def __init__(self):
        self.applied = {binding.attribute: binding.fallback for binding in CONTROL_SIGNALS.values()}

    def apply_control(self, control):
        self.applied = {key: getattr(control, key) for key in self.applied}

    def get_location(self):
        return SimpleNamespace(x=0, y=0, z=0)

    def get_acceleration(self):
        return SimpleNamespace(x=0.1, y=0.2, z=0.3)

    def get_angular_velocity(self):
        return SimpleNamespace(x=0, y=0, z=0)

    def get_transform(self):
        return SimpleNamespace(rotation=SimpleNamespace(yaw=0))


class World:
    def __init__(self, vehicle, delta_ns):
        self.vehicle, self.delta_ns = vehicle, delta_ns
        self.ticks = 0
        self.used_controls = []

    def get_snapshot(self):
        return SimpleNamespace(
            frame=self.ticks,
            timestamp=SimpleNamespace(elapsed_seconds=100 + self.ticks * self.delta_ns / 1e9),
        )

    def tick(self):
        self.used_controls.append(self.vehicle.applied.copy())
        self.ticks += 1
        return self.ticks

    def get_map(self):
        return SimpleNamespace(
            transform_to_geolocation=lambda _: SimpleNamespace(latitude=-8.05, longitude=-34.9)
        )


def run(output, omnet, delta_ns, horizon_ns):
    bridge = Phase1Bridge.__new__(Phase1Bridge)
    bridge.db = cantools.database.load_file(str(ROOT / "data/carla_multi_ecu.dbc"))
    bridge.message_producers = message_producers(
        bridge.db, ROOT / "data/carla_multi_ecu.dbc", ROOT / "integration/omnet/ecu_manifest.json"
    )
    bridge.controls = {binding.attribute: binding.fallback for binding in CONTROL_SIGNALS.values()}
    bridge.commands = bridge.controls | {"throttle": 0.4, "brake": 1.0}
    bridge._last_control_ns = {can_id: None for can_id in CONTROL_IDS.values()}
    bridge.vehicle = Vehicle()
    bridge.world = World(bridge.vehicle, delta_ns)
    bridge.delta_t = delta_ns / 1e9
    bridge.setup_timing()
    bridge._apply_surviving_controls(0)
    with simulator(output, omnet) as request, (output / "vehicle.jsonl").open("w") as log:
        bridge.sync = request
        with redirect_stdout(log):
            for now in range(0, horizon_ns, delta_ns):
                target = now + delta_ns
                bridge.step(now, target)
                bridge.advance_vehicle(target)
    assert (
        bridge.world.used_controls[0]["brake"] == 0
    ), "future delivery affected the preceding physics tick"
    assert (
        bridge.world.used_controls[1]["brake"] == 1
    ), "accepted control was not applied at the next boundary"
    assert all(value is not None for value in bridge._last_control_ns.values())
    events = [json.loads(line) for line in (output / "events.jsonl").read_text().splitlines()]
    delivered = {row["can_id"] for row in events if row["event"] == "rx_accept"}
    assert delivered == {
        message.frame_id for message in bridge.db.messages
    }, "not all DBC producers reached the bus"
    return len(events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "results/phase1-pipeline")
    parser.add_argument("--omnet-root", type=Path, default=ROOT / ".tools/omnetpp-6.0.2")
    args = parser.parse_args()
    output, omnet = args.output.resolve(), args.omnet_root.resolve()
    run(output / "20ms", omnet, 20_000_000, 420_000_000)
    run(output / "7ms", omnet, 7_000_000, 420_000_000)
    assert protocol_outcomes(output / "20ms/events.jsonl") == protocol_outcomes(
        output / "7ms/events.jsonl"
    ), "constant source snapshots changed network outcomes across CARLA tick sizes"
    print(
        f"PASS all DBC producers, production Python/native transport, exact timing and causal controls: {output}"
    )


if __name__ == "__main__":
    main()
