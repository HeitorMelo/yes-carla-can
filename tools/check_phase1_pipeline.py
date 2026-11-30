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
from can_cosim import FrameRelease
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


def run(output, omnet, delta_ns, horizon_ns, extra_frames=(), controller=None, settings=()):
    bridge = Phase1Bridge.__new__(Phase1Bridge)
    bridge.attack_controller = controller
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
    normal_releases = bridge.frame_releases
    pending = list(extra_frames)

    def frame_releases(now, target):
        due = [frame for frame in pending if frame.time_ns <= target]
        pending[:] = [frame for frame in pending if frame.time_ns > target]
        return normal_releases(now, target) + due

    bridge.frame_releases = frame_releases
    with simulator(output, omnet, settings) as request, (output / "vehicle.jsonl").open("w") as log:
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
    assert delivered == {message.frame_id for message in bridge.db.messages} | {
        frame.can_id for frame in extra_frames
    }, "not all submitted message IDs reached the bus"
    if extra_frames:
        records = [json.loads(line) for line in (output / "vehicle.jsonl").read_text().splitlines()]
        rejected = {
            r["frame_uid"]: r["reason"] for r in records if r["type"] == "application_reject"
        }
        assert rejected == {
            "unknown-id": "unknown_can_id",
            "short-control": "payload_length_mismatch",
        }
        accepted_controls = [
            r
            for r in events
            if r["event"] == "rx_accept"
            and r["ecu"] == "ActuatorGateway"
            and r["can_id"] == 0x600
            and r["dlc"] == 4
        ]
        assert bridge._last_control_ns[0x600] == max(
            r["time_ns"] for r in accepted_controls
        ), "application-rejected control refreshed freshness"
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
    run(
        output / "unexpected-frames",
        omnet,
        20_000_000,
        60_000_000,
        [
            FrameRelease(10_000, "Powertrain_ECU", 0x123, b"\x55", "unknown-id"),
            FrameRelease(20_000, "Powertrain_ECU", 0x600, b"\xff", "short-control"),
        ],
    )
    from attack_controller import AttackController

    class RecordingController(AttackController):
        def __init__(self):
            super().__init__()
            self.results = []

        def on_result(self, result):
            self.results.append(result)

    controller = RecordingController()
    uid = controller.reset_controller(1_000_000)
    run(
        output / "external-node",
        omnet,
        20_000_000,
        60_000_000,
        controller=controller,
        settings=("--**.externalNodeEnabled=true",),
    )
    assert [r.target_ns for r in controller.results] == [20_000_000, 40_000_000, 60_000_000]
    assert [(c.uid, c.status) for r in controller.results for c in r.commands] == [
        (uid, "submitted")
    ]
    assert any(
        o.event == "controller_reset_rejected" for r in controller.results for o in r.observations
    )
    print(
        f"PASS all DBC producers, application rejection, production transport, exact timing and causal controls: {output}"
    )


if __name__ == "__main__":
    main()
