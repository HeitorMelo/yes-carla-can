#!/usr/bin/env python3
"""Exercise the optional node over real lockstep transport; no strategies or CARLA server."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from can_cosim import NodeCommand, node_step_request, node_step_response, step_response
from check_can_cosim import simulator

ENABLED = ("--**.externalNodeEnabled=true",)


def exchange(request, now, target, commands=()):
    request.send_string(node_step_request(now, target, [], commands))
    return node_step_response(request.recv_string(), now, target, commands)


def run(output, omnet):
    with simulator(output / "disabled", omnet) as request:
        request.send_string("STEP3 1000")
        assert request.recv_string() == "ERR3 0 external_node_disabled\n"
        request.send_string("STEP2 1000")
        assert step_response(request.recv_string(), 0, 1000) == []

    with simulator(output / "commands", omnet, ENABLED) as request:
        # Malformed requests leave the simulator paused and can be corrected.
        for body in (
            "NODE 0 x RESET extra",
            "NODE 0 x RESET\nNODE 1 x RESET",
            "NODE -1 x RESET",
            "NODE 0 x SEND 2048 55",
        ):
            request.send_string("STEP3 1000000\n" + body)
            assert request.recv_string() == "ERR3 0 invalid_request\n"
        request.send_string("STEP3")
        assert request.recv_string() == "ERR3 0 invalid_request\n"
        result = exchange(request, 0, 1_000_000, [NodeCommand(0, "send", "SEND", 291, b"\x55")])
        assert result.node_name == "External_ECU" and result.bit_ns == 2000
        assert [(d.source, d.uid, d.can_id, d.payload) for d in result.deliveries] == [
            ("External_ECU", "send", 291, b"\x55")
        ]
        assert result.commands[0].status == "submitted"
        assert any(o.event == "tx_success" and o.ecu == "External_ECU" for o in result.observations)
        assert not any(o.event.startswith("wire_") for o in result.observations)

        result = exchange(
            request,
            1_000_000,
            2_000_000,
            [
                NodeCommand(1_000_000, "release", "DRIVE", duration_bits=2),
                NodeCommand(1_000_000, "overlap", "DRIVE", duration_bits=2),
                NodeCommand(1_100_000, "bad-target", "LOCAL_SAMPLE", target="Missing"),
                NodeCommand(1_200_000, "reset", "RESET"),
            ],
        )
        assert [r.status for r in result.commands] == [
            "submitted",
            "rejected",
            "rejected",
            "submitted",
        ]
        assert result.commands[1].reason == "invalid_digital_interval"
        assert any(o.event == "controller_reset_rejected" for o in result.observations)
        result = exchange(request, 2_000_000, 3_000_000, [NodeCommand(2_000_000, "next", "SEND")])
        assert len(result.deliveries) == 1
        assert exchange(request, 3_000_000, 4_000_000).commands == []

    with simulator(output / "wire", omnet, ENABLED + ("--**.externalObserveBits=true",)) as request:
        result = exchange(request, 0, 100_000, [NodeCommand(0, "idle", "DRIVE", duration_bits=2)])
        assert any(o.event == "wire_sample" and not o.dominant for o in result.observations)
        assert not result.deliveries and result.dropped_observations == 0

    with simulator(
        output / "bounded", omnet, ENABLED + ("--**.external.maxObservations=1",)
    ) as request:
        result = exchange(request, 0, 1_000_000, [NodeCommand(0, "bounded", "SEND")])
        assert len(result.observations) == 1 and result.dropped_observations > 0
        assert len(result.commands) == len(result.deliveries) == 1
        assert exchange(request, 1_000_000, 2_000_000).dropped_observations == 0

    commands = [
        NodeCommand(0, "first", "SEND", 291, b"\x55"),
        NodeCommand(150_003, "second", "SEND", 292, b"\xaa"),
    ]
    delivered = []
    for name, boundaries in (
        ("coarse", [1_000_000]),
        ("fine", [1, 2, 100_000, 150_003, 150_004, 500_000, 1_000_000]),
    ):
        now, pending, copies = 0, list(commands), []
        with simulator(output / name, omnet, ENABLED) as request:
            for target in boundaries:
                due = [c for c in pending if c.time_ns <= target]
                pending = [c for c in pending if c.time_ns > target]
                copies.extend(exchange(request, now, target, due).deliveries)
                now = target
        assert not pending and len(copies) == 2
        delivered.append(copies)
    assert delivered[0] == delivered[1], "window partition changed external-node delivery"

    with simulator(
        output / "confined",
        omnet,
        ENABLED + ('--**.bus.initialCounters="External_ECU,256,0"', '--**.bus.traceFile=""'),
    ) as request:
        result = exchange(request, 0, 1_000_000, [NodeCommand(0, "blocked", "SEND")])
        assert result.commands[0].status == "submitted" and not result.deliveries
        assert any(
            o.event == "tx_blocked_bus_off" and o.tec == 256 for o in result.observations
        ), "diagnostics must work without file tracing"

    with simulator(
        output / "renamed-reset",
        omnet,
        ENABLED
        + (
            '--**.externalNodeName="Experiment_ECU"',
            '--**.bus.initialCounters="Experiment_ECU,256,0"',
            '--**.bus.controllerPolicies="Experiment_ECU,retry,ack,manual"',
        ),
    ) as request:
        result = exchange(
            request,
            0,
            1_000_000,
            [NodeCommand(0, "reset", "RESET"), NodeCommand(10_000, "healthy", "SEND")],
        )
        assert result.node_name == "Experiment_ECU"
        assert [d.source for d in result.deliveries] == ["Experiment_ECU"]
        assert any(o.event == "controller_reset" and o.tec == 0 for o in result.observations)

    print(
        f"PASS external node: admission, transport, observations, bounds and disabled compatibility: {output}"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--omnet", type=Path, default=ROOT / ".tools/omnetpp-6.0.2")
    args = parser.parse_args()
    run(args.output.resolve(), args.omnet.resolve())


if __name__ == "__main__":
    main()
