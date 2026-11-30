#!/usr/bin/env python3
"""Run a 16-second live CARLA/CAN acceptance check and write a portable report.

Starts the native bridge, drives the production coordinator, and restores world
settings on exit. Run on an empty CARLA world with no other ticking client.
"""

from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import socket
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from can_cosim import NANOSECONDS, nanoseconds
from can_vehicle_signals import CONTROL_SIGNALS
from phase1_bridge import Phase1Bridge

DURATION_NS = 16 * NANOSECONDS


def scenario(now_ns):
    """Commands are held during each window; intervals use network time."""
    seconds = now_ns / NANOSECONDS
    if seconds < 2:
        return "settle", 0.0, 1.0, 0.0
    if seconds < 6:
        return "accelerate", 0.45, 0.0, 0.0
    if seconds < 7:
        return "steer", 0.45, 0.0, 0.12
    if seconds < 8:
        return "straight", 0.45, 0.0, 0.0
    if seconds < 10:
        return "throttle_gap", 0.45, 0.0, 0.0
    if seconds < 12:
        return "resume", 0.35, 0.0, 0.0
    return "brake", 0.0, 1.0, 0.0


def emit(record):
    print(json.dumps(record), flush=True)


class LiveCheck(Phase1Bridge):
    def __init__(self, endpoint, **options):
        super().__init__(**options)
        self.endpoint = endpoint
        self.sent = {}
        self.received = set()
        self.message_counts = {}
        self.samples = []
        self.failures = []
        self.failure_count = 0
        self.latest_values = {}
        self.step_seconds = 0.0
        self.vehicle_seconds = 0.0

    def require(self, condition, description):
        if not condition:
            self.failure_count += 1
            if len(self.failures) < 100:
                self.failures.append(description)

    def setup_carla(self):
        if self.client.get_world().get_actors().filter("vehicle.*"):
            raise RuntimeError("Use an empty CARLA world: the live check spawns its own vehicle")
        super().setup_carla()
        self.vehicle.set_autopilot(False)
        self.runtime = {
            "client_version": self.client.get_client_version(),
            "server_version": self.client.get_server_version(),
            "map": self.world.get_map().name,
            "vehicle": self.vehicle.type_id,
            "vehicle_id": self.vehicle.id,
        }

    def setup_timing(self):
        super().setup_timing()
        self.loop_started = time.perf_counter()
        self.last_applied = None

    def update_controls_window(self):
        _, throttle, brake, steer = scenario(self.network_ns)
        self.commands.update(throttle=throttle, brake=brake, steer=steer)

    def frame_releases(self, now_ns, target_ns):
        frames = super().frame_releases(now_ns, target_ns)
        submitted = []
        for frame in frames:
            # Omit production at the source, retaining the normal CAN/receiver
            # path. This tests application freshness, not controller bus-off.
            if frame.can_id == 0x600 and 8 * NANOSECONDS <= frame.time_ns < 10 * NANOSECONDS:
                emit({"type": "omitted_release", "uid": frame.uid, "time_ns": frame.time_ns})
                continue
            self.sent[frame.uid] = frame
            submitted.append(frame)
        return submitted

    def receive_delivery(self, delivery, harvested_ns):
        frame = self.sent.get(delivery.uid)
        self.require(frame is not None, f"unknown delivery {delivery.uid}")
        if frame is not None:
            self.require(
                (delivery.can_id, delivery.payload, delivery.source, delivery.released_ns)
                == (frame.can_id, frame.payload, frame.ecu, frame.time_ns),
                f"delivery content/provenance mismatch {delivery.uid}",
            )
        self.require(delivery.uid not in self.received, f"duplicate delivery {delivery.uid}")
        self.require(delivery.receiver == "ActuatorGateway", "unexpected delivery endpoint")
        self.received.add(delivery.uid)
        emit(
            {
                "type": "delivery",
                "harvested_ns": harvested_ns,
                **asdict(delivery),
                "payload": delivery.payload.hex(),
            }
        )
        accepted = super().receive_delivery(delivery, harvested_ns)
        self.require(accepted, f"application rejected delivery {delivery.uid}")
        if not accepted:
            return False

        message = self.db.get_message_by_frame_id(delivery.can_id)
        self.message_counts[message.name] = self.message_counts.get(message.name, 0) + 1
        binding = CONTROL_SIGNALS.get(message.name)
        if binding:
            decoded = message.decode(delivery.payload, decode_choices=False)
            self.latest_values[binding.attribute] = binding.decode(
                decoded[f"{message.name}_signal"]
            )
        return True

    def step(self, now_ns, target_ns):
        started = time.perf_counter()
        super().step(now_ns, target_ns)
        self.step_seconds += time.perf_counter() - started

    def advance_vehicle(self, target_ns):
        started = time.perf_counter()
        super().advance_vehicle(target_ns)
        self.vehicle_seconds += time.perf_counter() - started
        elapsed = self.world.get_snapshot().timestamp.elapsed_seconds - self.carla_origin
        self.require(
            abs(elapsed - target_ns / NANOSECONDS) <= max(1e-6, target_ns / NANOSECONDS * 1e-7),
            "CARLA/network clock mismatch",
        )
        for message_name, binding in CONTROL_SIGNALS.items():
            message = self.db.get_message_by_frame_id(binding.can_id)
            accepted = self._last_control_ns[binding.can_id]
            expiry = max(nanoseconds((message.cycle_time or 100) / 1000) * 2, self.delta_ns)
            fresh = accepted is not None and target_ns - accepted <= expiry
            expected = self.latest_values.get(binding.attribute) if fresh else binding.fallback
            self.require(
                self.controls[binding.attribute] == expected,
                f"freshness/control mismatch {message_name} at {target_ns}",
            )
            self.require(
                accepted is None or accepted <= target_ns,
                f"future control acceptance {message_name}",
            )

        # CARLA reports the control used by the physics tick just completed.
        # The new boundary's control has only just been sent for the next tick.
        actual = self.vehicle.get_control()
        if self.last_applied is not None:
            for name in ("throttle", "brake", "steer"):
                self.require(
                    abs(getattr(actual, name) - self.last_applied[name]) < 1e-5,
                    f"CARLA applied-control mismatch {name} at {target_ns}",
                )
        self.last_applied = self.controls.copy()
        velocity = self.vehicle.get_velocity()
        location = self.vehicle.get_location()
        row = {
            "type": "vehicle_sample",
            "time_ns": target_ns,
            "phase": scenario(target_ns - self.delta_ns)[0],
            "speed_mps": math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2),
            "position": [location.x, location.y, location.z],
            "yaw_degrees": self.vehicle.get_transform().rotation.yaw,
            "controls": self.controls.copy(),
            "clock_error_ns": nanoseconds(elapsed) - target_ns,
        }
        self.samples.append(row)
        emit(row)

    def teardown(self):
        if hasattr(self, "loop_started"):
            self.loop_seconds = time.perf_counter() - self.loop_started
        super().teardown()

    def report(self, min_rtf):
        self.require(len(self.samples) == DURATION_NS // self.delta_ns, "incomplete tick count")
        self.require(
            set(self.message_counts) == {m.name for m in self.db.messages},
            "not all DBC messages delivered",
        )
        # Frames released in the final 5 ms may still be in flight at STOP.
        missing = [
            uid
            for uid, f in self.sent.items()
            if f.time_ns <= DURATION_NS - 5_000_000 and uid not in self.received
        ]
        self.require(not missing, f"undelivered frames before drain margin: {missing[:5]}")
        gap = [r for r in self.samples if 8.5e9 <= r["time_ns"] < 10e9]
        resumed = [r for r in self.samples if 10.3e9 <= r["time_ns"] < 12e9]
        self.require(
            bool(gap) and all(r["controls"]["throttle"] == 0 for r in gap),
            "throttle did not fall back during the source gap",
        )
        self.require(
            bool(resumed) and all(r["controls"]["throttle"] > 0.3 for r in resumed),
            "throttle did not recover after source resumed",
        )
        accelerating = [r for r in self.samples if r["phase"] == "accelerate"]
        braking = [r for r in self.samples if r["phase"] == "brake"]
        self.require(
            bool(accelerating) and max(r["speed_mps"] for r in accelerating) > 1,
            "vehicle did not accelerate above 1 m/s; check spawn/world conditions",
        )
        self.require(
            bool(braking) and braking[-1]["speed_mps"] < 0.5,
            "vehicle did not stop below 0.5 m/s in braking phase",
        )
        steering = [r for r in self.samples if r["phase"] == "steer"]
        if steering:
            yaw_change = (
                steering[-1]["yaw_degrees"] - steering[0]["yaw_degrees"] + 180
            ) % 360 - 180
            self.require(
                abs(yaw_change) > 0.5,
                "vehicle heading did not change by 0.5 degrees during steering",
            )
        rtf = DURATION_NS / NANOSECONDS / self.loop_seconds
        return {
            "functional_pass": self.failure_count == 0,
            "failures": self.failures,
            "failure_count": self.failure_count,
            "runtime": self.runtime,
            "ticks": len(self.samples),
            "simulated_seconds": DURATION_NS / NANOSECONDS,
            "wall_loop_seconds": self.loop_seconds,
            "rtf": rtf,
            "minimum_rtf": min_rtf,
            "performance_pass": rtf >= min_rtf,
            "network_step_wall_seconds": self.step_seconds,
            "vehicle_advance_wall_seconds": self.vehicle_seconds,
            "delivered_by_message": self.message_counts,
            "max_absolute_clock_error_ns": max(abs(r["clock_error_ns"]) for r in self.samples),
            "maximum_speed_mps": max(r["speed_mps"] for r in self.samples),
            "final_speed_mps": self.samples[-1]["speed_mps"],
            "scope": "16 s default DBC workload; not a worst-case or sustained RTF guarantee",
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--fixed-delta", type=float, default=0.02)
    parser.add_argument("--timeout", type=float, default=30)
    parser.add_argument("--min-rtf", type=float, default=1.0)
    parser.add_argument(
        "--rendering", action="store_true", help="enable CARLA rendering during the live check"
    )
    parser.add_argument("--output", type=Path, default=ROOT / "results/live-carla-complete")
    parser.add_argument("--omnet-root", type=Path, default=ROOT / ".tools/omnetpp-6.0.2")
    args = parser.parse_args()
    delta_ns = nanoseconds(args.fixed_delta)
    if not delta_ns or DURATION_NS % delta_ns or not 0 < args.fixed_delta <= 0.1:
        parser.error("fixed delta must divide 16 seconds exactly and be at most 0.1 s")
    if not math.isfinite(args.min_rtf) or args.min_rtf < 0:
        parser.error("minimum RTF must be finite and nonnegative")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        endpoint = f"tcp://127.0.0.1:{probe.getsockname()[1]}"
    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = f"{args.omnet_root.resolve() / 'lib'}:{env.get('LD_LIBRARY_PATH', '')}"
    native = ROOT / "omnet/src/canlab"
    revision = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True
    ).stdout.strip()
    report = {
        "functional_pass": False,
        "performance_pass": False,
        "revision": revision,
        "python": platform.python_version(),
        "arguments": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
    }
    bridge = None
    try:
        report["source_sha256"] = {
            name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in (
                "phase1_bridge.py",
                "attack_controller.py",
                "bridge_manager.py",
                "can_cosim.py",
                "can_vehicle_signals.py",
                "tools/check_live_carla.py",
                "data/carla_multi_ecu.dbc",
                "integration/omnet/ecu_manifest.json",
            )
        }
        report["native_sha256"] = hashlib.sha256(native.read_bytes()).hexdigest()
        with (output / "native.log").open("w") as log:
            process = subprocess.Popen(
                [
                    str(native),
                    "-u",
                    "Cmdenv",
                    "-n",
                    str(ROOT / "omnet/ned"),
                    "-f",
                    str(ROOT / "omnet/simulations/cosim.ini"),
                    f'--**.bridge.endpoint="{endpoint}"',
                ],
                cwd=output,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            try:
                with (
                    (output / "vehicle.jsonl").open("w") as vehicle_log,
                    redirect_stdout(vehicle_log),
                ):
                    bridge = LiveCheck(
                        endpoint,
                        dbc_path=ROOT / "data/carla_multi_ecu.dbc",
                        host=args.host,
                        port=args.port,
                        fixed_delta=args.fixed_delta,
                        timeout=args.timeout,
                        rendering=args.rendering,
                        throttle=0,
                        brake=1,
                    )
                    bridge.run(max_ticks=DURATION_NS // delta_ns)
                report.update(bridge.report(args.min_rtf))
                report["native_exit_code"] = process.wait(timeout=10)
                if report["native_exit_code"] != 0:
                    report["functional_pass"] = False
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
    except (Exception, KeyboardInterrupt):
        report["functional_pass"] = False
        report["error"] = traceback.format_exc()
        (output / "error.log").write_text(report["error"])
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    print(f"Share {output / 'report.json'} and {output / 'vehicle.jsonl'} (plus logs if failed).")
    return 0 if report["functional_pass"] and report["performance_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
