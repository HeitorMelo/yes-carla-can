#!/usr/bin/env python3
"""Compare real ZeroMQ coarse/fine stepping and precise acceptance boundaries."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import sys

import zmq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from can_cosim import FrameRelease, step_request, step_response


@contextmanager
def simulator(output, omnet, settings=()):
    output.mkdir(parents=True, exist_ok=True)
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    endpoint = f"tcp://127.0.0.1:{port}"
    env = dict(
        os.environ, LD_LIBRARY_PATH=f"{omnet / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}"
    )
    context = zmq.Context()
    request = context.socket(zmq.REQ)
    request.setsockopt(zmq.LINGER, 0)
    request.setsockopt(zmq.RCVTIMEO, 10000)
    request.setsockopt(zmq.SNDTIMEO, 10000)
    with (output / "run.log").open("w") as log:
        process = subprocess.Popen(
            [
                str(ROOT / "omnet/src/canlab"),
                "-u",
                "Cmdenv",
                "-n",
                str(ROOT / "omnet/ned"),
                "-f",
                str(ROOT / "omnet/simulations/cosim.ini"),
                f'--**.bridge.endpoint="{endpoint}"',
                '--**.bus.traceFile="events.jsonl"',
                "--**.observer.enabled=true",
                *settings,
            ],
            cwd=output,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        request.connect(endpoint)
        try:
            yield request
            request.send_string("STOP")
            assert request.recv_string() == "BYE"
            assert process.wait(timeout=10) == 0, f"simulator failed: {output / 'run.log'}"
        finally:
            request.close()
            context.term()
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=10)


def exchange(output, omnet, frames, boundaries):
    now = 0
    pending = list(frames)
    deliveries = []
    with simulator(output, omnet) as request:
        for target in boundaries:
            due = [frame for frame in pending if frame.time_ns <= target]
            pending = [frame for frame in pending if frame.time_ns > target]
            request.send_string(step_request(now, target, due))
            deliveries.extend(step_response(request.recv_string(), now, target))
            now = target
    assert not pending
    return deliveries


def protocol_outcomes(path):
    names = {"rx_accept", "tx_success", "arbitration_lost", "retry_scheduled", "bus_off"}
    ignored = {"run", "run_number", "seed"}
    return sorted(
        json.dumps({k: v for k, v in row.items() if k not in ignored}, sort_keys=True)
        for line in path.read_text().splitlines()
        if (row := json.loads(line))["event"] in names
    )


def standalone(output, omnet):
    output.mkdir(parents=True, exist_ok=True)
    env = dict(
        os.environ, LD_LIBRARY_PATH=f"{omnet / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}"
    )
    command = [
        str(ROOT / "omnet/src/canlab"),
        "-u",
        "Cmdenv",
        "-n",
        str(ROOT / "omnet/ned"),
        "-f",
        str(ROOT / "omnet/simulations/omnetpp.ini"),
        "-c",
        "Baseline",
        "--sim-time-limit=3000000ns",
        '--**.powertrain.frameSpecs="0x123,1000000,0,1,55;0x124,0,150003,1,55"',
        '--**.chassis.frameSpecs="0x100,0,150003,1,aa"',
        '--**.adas.frameSpecs="0x125,0,10000000,1,00"',
        '--**.body.frameSpecs="0x126,0,10000000,1,00"',
    ]
    with (output / "run.log").open("w") as log:
        subprocess.run(
            command,
            cwd=output,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=30,
            check=True,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "results/can-cosim-timing")
    parser.add_argument("--omnet-root", type=Path, default=ROOT / ".tools/omnetpp-6.0.2")
    args = parser.parse_args()
    output, omnet = args.output.resolve(), args.omnet_root.resolve()
    frames = [
        FrameRelease(0, "Powertrain_ECU", 0x123, b"\x55", "Powertrain_ECU:123:0"),
        FrameRelease(150003, "Chassis_ECU", 0x100, b"\xaa", "Chassis_ECU:100:0"),
        FrameRelease(150003, "Powertrain_ECU", 0x124, b"\x55", "Powertrain_ECU:124:0"),
        FrameRelease(1_000_000, "Powertrain_ECU", 0x123, b"\x55", "Powertrain_ECU:123:1"),
        FrameRelease(2_000_000, "Powertrain_ECU", 0x123, b"\x55", "Powertrain_ECU:123:2"),
    ]
    coarse = exchange(output / "coarse", omnet, frames, [3_000_000])
    boundaries = [
        1,
        102001,
        102002,
        104002,
        110001,
        150003,
        150004,
        600000,
        1_000_000,
        1_000_001,
        2_000_000,
        3_000_000,
    ]
    fine = exchange(output / "fine", omnet, frames, boundaries)
    assert coarse == fine, "step partition changed delivery timestamps or identities"
    assert len(coarse) == 5 and coarse[0].accepted_ns == 102002
    assert coarse[1].can_id == 0x100 and coarse[1].released_ns == 150003
    assert protocol_outcomes(output / "coarse/events.jsonl") == protocol_outcomes(
        output / "fine/events.jsonl"
    )

    assert (output / "coarse/wire-observations.jsonl").read_text() == (
        output / "fine/wire-observations.jsonl"
    ).read_text(), "step partition changed passive observation"
    standalone(output / "standalone", omnet)
    assert protocol_outcomes(output / "standalone/events.jsonl") == protocol_outcomes(
        output / "coarse/events.jsonl"
    ), "standalone and stepped node outcomes differ"

    with simulator(output / "legacy", omnet) as request:
        request.send_string("STEP 1000\nPowertrain_ECU 291 55")
        assert request.recv_string() == "OK\n"
        request.send_string("STEP 1000000")
        assert request.recv_string().splitlines() == ["OK", "291 55"]
    (output / "summary.json").write_text(
        json.dumps(
            {
                "precise_deliveries": [
                    delivery.__dict__ | {"payload": delivery.payload.hex()} for delivery in coarse
                ],
                "step_partitions_equal": True,
                "standalone_equal": True,
                "legacy_protocol": True,
            },
            indent=2,
        )
        + "\n"
    )
    print(
        f"PASS precise acceptance, scheduled releases, arbitration, coarse/fine equivalence and legacy protocol: {output}"
    )


if __name__ == "__main__":
    main()
