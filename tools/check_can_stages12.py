#!/usr/bin/env python3
"""Build and check the standalone Stage 1-2 subset; leave results outside source.

The temporary build uses the production CAN/apps files and the Stage12Fixture.
CosimBridge (ZeroMQ) and the unconnected legacy driver are excluded. No
production source is patched or instrumented. Requires OMNeT++ 6.0.2 and make.
"""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
NODES = ["Powertrain_ECU", "Chassis_ECU", "ADAS_ECU", "Body_ECU", "ActuatorGateway"]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def events(rows, name, ecu=None):
    return [r for r in rows if r["event"] == name and (ecu is None or r["ecu"] == ecu)]


def outcomes(rows):
    """Ignore ordering of independent rows, run metadata, and queue bookkeeping."""
    names = {
        "rx_accept",
        "tx_success",
        "receiver_error",
        "bit_error",
        "ack_error",
        "node_recovered",
        "node_flag_started",
        "retry_scheduled",
        "bus_off",
        "tx_blocked_bus_off",
        "receiver_error_context",
        "ack_counter_context",
        "recovery_transition",
        "overload_started",
        "tx_failed",
        "controller_reset_requested",
        "controller_reset_rejected",
        "controller_reset",
    }
    ignored = {"run", "run_number", "seed", "queue_depth"}
    return Counter(
        json.dumps({k: v for k, v in row.items() if k not in ignored}, sort_keys=True)
        for row in rows
        if row["event"] in names
    )


class Checks:
    def __init__(self, binary, env, output):
        self.binary, self.env, self.output = binary, env, output
        self.results = []

    def run(self, name, overrides=None, expected_error=None, original=False):
        folder = self.output / name
        folder.mkdir(parents=True, exist_ok=True)
        settings = {
            "network": "canlab.CanLabNetwork" if original else "stage12.Stage12Network",
            "sim-time-limit": "3s" if original else "3ms",
        }
        settings.update(overrides or {})
        command = [
            str(self.binary),
            "-u",
            "Cmdenv",
            "-n",
            f"{ROOT / 'omnet/ned'}:{ROOT / 'tests/omnet'}",
            "-f",
            str(ROOT / "omnet/simulations/omnetpp.ini"),
            "-c",
            "Baseline",
        ]
        for key, value in settings.items():
            if isinstance(value, str) and key.endswith(
                (
                    "frameSpecs",
                    "ecuNames",
                    "initialCounters",
                    "sampleSpecs",
                    "digitalSpecs",
                    "digitalBits",
                    "controllerPolicies",
                    "resetSpecs",
                )
            ):
                value = json.dumps(value)
            command.append(f"--{key}={value}")
        completed = subprocess.run(
            command,
            cwd=folder,
            env=self.env,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=60,
        )
        (folder / "run.log").write_text(completed.stdout)
        if expected_error:
            require(
                completed.returncode != 0 and expected_error in completed.stdout,
                f"{name}: expected {expected_error!r}; see {folder / 'run.log'}",
            )
        else:
            require(
                completed.returncode == 0, f"{name}: simulation failed; see {folder / 'run.log'}"
            )
        trace = folder / "events.jsonl"
        rows = (
            [json.loads(line) for line in trace.read_text().splitlines()] if trace.exists() else []
        )
        self.results.append({"case": name, "events": len(rows), "expected_error": expected_error})
        print(f"PASS {name}", flush=True)
        return rows

    def verify(self):
        healthy = self.check_healthy()
        self.check_local_ack()
        self.check_passive_receiver(healthy)
        self.check_passive_transmitter()
        self.check_active_receiver()
        self.check_bus_off()
        self.check_admission(healthy)
        self.check_controller_policies(healthy)
        self.check_recovery_and_completion()
        self.check_digital_observation()
        self.check_original()
        (self.output / "summary.json").write_text(json.dumps(self.results, indent=2) + "\n")

    def check_healthy(self):
        healthy = self.run("healthy")
        require(len(events(healthy, "tx_success")) == 3, "healthy: three successful frames")
        require(len(events(healthy, "rx_accept")) == 12, "all four nontransmitting nodes receive")
        require(
            len(events(healthy, "actuator_update")) == 3, "only gateway application output needed"
        )
        require(not events(healthy, "receiver_error"), "healthy: no errors")
        tx_times = {r["frame_uid"]: r["time_ns"] for r in events(healthy, "tx_success")}
        require(
            all(
                r["time_ns"] == tx_times[r["frame_uid"]] - 2000
                for r in events(healthy, "rx_accept")
            ),
            "receive acceptance precedes transmit success by one bit",
        )
        off = self.run("observer-off", {"**.observer.enabled": "false"})
        require(outcomes(off) == outcomes(healthy), "observer changed protocol outcomes")
        reversed_nodes = self.run("reversed-nodes", {"**.bus.ecuNames": ",".join(reversed(NODES))})
        require(
            outcomes(reversed_nodes) == outcomes(healthy), "node order changed protocol outcomes"
        )
        return healthy

    def check_local_ack(self):
        local_ack = self.run(
            "local-missing-ack",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.fixture.faultAt": "88001ns",
                "**.fixture.dominant": "false",
            },
        )
        ack_errors = events(local_ack, "ack_error", "Powertrain_ECU")
        require(
            len(ack_errors) == 1
            and ack_errors[0]["time_ns"] == 88002
            and (ack_errors[0]["tec_before"], ack_errors[0]["tec_after"]) == (0, 8),
            "locally missing ACK must increment transmitter TEC exactly once",
        )
        wire = [
            json.loads(line)
            for line in (self.output / "local-missing-ack/wire-observations.jsonl")
            .read_text()
            .splitlines()
        ]
        require(
            any(r["time_ns"] == 88002 and r["dominant"] for r in wire),
            "shared wire must retain dominant ACK despite the local observation fault",
        )
        retried = events(local_ack, "tx_attempt", "Powertrain_ECU")
        require(
            retried[0]["frame_uid"] == retried[1]["frame_uid"]
            and retried[1]["attempt"] == 2
            and len(events(local_ack, "tx_success")) == 3,
            "local missing ACK must retry the original frame successfully",
        )

        other_busoff = ";".join(f"{node},256,0" for node in NODES[1:])
        local_ack_present = self.run(
            "local-ack-present",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.fixture.faultAt": "88001ns",
                "**.fixture.dominant": "true",
                "**.sender.maxReleases": "1",
                "**.bus.initialCounters": other_busoff,
            },
        )
        successes = events(local_ack_present, "tx_success")
        require(
            len(successes) == 1
            and not events(local_ack_present, "ack_error")
            and successes[0]["wire_samples"][44] == "0"
            and not events(local_ack_present, "rx_accept"),
            "locally observed ACK controls TX outcome without changing wire or bus-off receivers",
        )

    def check_passive_receiver(self, healthy):
        local = self.run(
            "passive-receiver",
            {"**.fixture.enabled": "true", "**.bus.initialCounters": "Chassis_ECU,0,128"},
        )
        errors = events(local, "receiver_error", "Chassis_ECU")
        require(
            len(errors) == 1 and errors[0]["rec_before"] == 128 and errors[0]["rec_after"] == 129,
            "local receiver: REC 128 -> 129 exactly once",
        )
        require(errors[0]["time_ns"] == 34002, "local error at stuff-bit sample 17")
        accepted = events(local, "rx_accept", "Chassis_ECU")
        require(
            len(accepted) == 2
            and accepted[0]["rec_before"] >= 128
            and accepted[0]["rec_after"] == 119,
            "local receiver must reject first and accept later",
        )
        require(
            len(events(local, "tx_success")) == 3 and len(events(local, "actuator_update")) == 3,
            "local receiver fault affected healthy delivery",
        )
        require(
            [r["wire_samples"] for r in events(local, "tx_success")]
            == [r["wire_samples"] for r in events(healthy, "tx_success")],
            "local sample fault must not change the shared wire",
        )
        recovery = events(local, "node_recovered", "Chassis_ECU")
        require(
            len(recovery) == 1 and recovery[0]["time_ns"] < accepted[0]["time_ns"],
            "local receiver re-entry before next accepted frame",
        )
        local_off = self.run(
            "passive-receiver-observer-off",
            {
                "**.fixture.enabled": "true",
                "**.bus.initialCounters": "Chassis_ECU,0,128",
                "**.observer.enabled": "false",
            },
        )
        require(outcomes(local_off) == outcomes(local), "observer changed passive receiver outcome")

    def check_passive_transmitter(self):
        tx = self.run(
            "passive-transmitter",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.bus.initialCounters": "Powertrain_ECU,128,0",
            },
        )
        errors = events(tx, "bit_error", "Powertrain_ECU")
        require(
            len(errors) == 1 and (errors[0]["tec_before"], errors[0]["tec_after"]) == (128, 136),
            "passive transmitter: TEC 128 -> 136",
        )
        require(
            len(events(tx, "receiver_error")) == 4,
            "receivers must independently detect abandoned frame",
        )
        require(
            all(r["time_ns"] == 44002 for r in events(tx, "receiver_error")),
            "receivers detect six consecutive recessive bits at sample 22",
        )
        require(len(events(tx, "tx_success")) == 3, "passive transmitter must retry successfully")
        attempts = events(tx, "tx_attempt", "Powertrain_ECU")
        require(
            attempts[0]["frame_uid"] == attempts[1]["frame_uid"]
            and (attempts[0]["attempt"], attempts[1]["attempt"]) == (1, 2),
            "retry identity",
        )
        recovered = events(tx, "node_recovered", "Powertrain_ECU")[0]
        require(recovered["time_ns"] == 78002, "mixed flag, delimiter and intermission timing")
        require(
            attempts[1]["time_ns"] >= recovered["time_ns"] + 17999,
            "retry must follow recovery, bit boundary, and eight suspend bits",
        )
        reverse_tx = self.run(
            "passive-transmitter-reversed",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.bus.initialCounters": "Powertrain_ECU,128,0",
                "**.bus.ecuNames": ",".join(reversed(NODES)),
            },
        )
        require(outcomes(reverse_tx) == outcomes(tx), "node order changed mixed flag outcomes")
        during_suspend = self.run(
            "receive-during-suspension",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.bus.initialCounters": "Powertrain_ECU,128,0",
                "**.other.frameSpecs": f"0x124,0,{recovered['time_ns'] + 3999},1,aa",
            },
        )
        other_success = events(during_suspend, "tx_success", "Chassis_ECU")[0]
        require(
            any(
                r["can_id"] == 0x124 and r["time_ns"] == other_success["time_ns"] - 2000
                for r in events(during_suspend, "rx_accept", "Powertrain_ECU")
            ),
            "suspended transmitter must receive traffic released during its wait",
        )

    def check_active_receiver(self):
        active = self.run("active-receiver", {"**.fixture.enabled": "true"})
        rx_error = events(active, "receiver_error", "Chassis_ECU")[0]
        tx_error = events(active, "bit_error", "Powertrain_ECU")[0]
        require(
            tx_error["time_ns"] > rx_error["time_ns"], "transmitter must observe later flag bits"
        )
        context = events(active, "receiver_error_context", "Chassis_ECU")
        require(
            len(context) == 1 and context[0]["rec_after"] - context[0]["rec_before"] == 8,
            "receiver first dominant after its own flag adds REC 8 once",
        )
        require(len(events(active, "tx_success")) == 3, "active flag retry")

    def check_bus_off(self):
        off_nodes = ";".join(f"{node},256,0" for node in NODES[1:])
        noack = self.run(
            "isolated-passive-ack", {"**.bus.initialCounters": "Powertrain_ECU,128,0;" + off_nodes}
        )
        ack = events(noack, "ack_error")
        require(
            len(ack) > 5 and all(r["tec_before"] == r["tec_after"] == 128 for r in ack),
            "isolated passive missing ACK must not escalate TEC",
        )
        require(
            not events(noack, "rx_accept") and not events(noack, "tx_success"),
            "bus-off receivers must neither ACK nor receive",
        )
        require(
            not [r for r in events(noack, "node_flag_started") if r["ecu"] != NODES[0]],
            "bus-off receivers must not signal",
        )
        passive_ack = self.run(
            "passive-ack-independent-acceptance",
            {"**.bus.initialCounters": "Powertrain_ECU,128,0", "**.bus.ackEnabled": "false"},
        )
        require(
            events(passive_ack, "rx_accept") and not events(passive_ack, "tx_success"),
            "accepting receivers must coexist with passive missing-ACK retries",
        )
        require(
            all(r["tec_after"] == 128 for r in events(passive_ack, "ack_error")),
            "passive missing ACK without dominant flag context preserves TEC",
        )

        busoff = self.run(
            "bus-off-transmitter",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.bus.initialCounters": "Powertrain_ECU,248,0",
                "**.sender.frameSpecs": "0x123,1000000,0,1,55;0x124,0,0,1,aa",
            },
        )
        require(len(events(busoff, "bus_off")) == 1, "seeded transmitter enters bus-off")
        require(
            not events(busoff, "retry_scheduled") and not events(busoff, "tx_success"),
            "bus-off transmitter cannot retry",
        )
        require(len(events(busoff, "tx_blocked_bus_off")) >= 2, "new bus-off requests blocked")
        require(
            any(
                r["reason"] == "pending_frame_removed" for r in events(busoff, "tx_blocked_bus_off")
            ),
            "queued bus-off request must be removed",
        )
        require(
            not events(busoff, "node_flag_started", "Powertrain_ECU"),
            "bus-off node cannot drive flag",
        )

    def check_admission(self, healthy):
        arb_settings = {"**.other.frameSpecs": "0x100,0,0,1,aa"}
        arb = self.run("arbitration", arb_settings)
        require(events(arb, "arbitration_lost", "Powertrain_ECU"), "arbitration loss recorded")
        require(
            [r["can_id"] for r in events(arb, "actuator_update")][:2] == [0x100, 0x123],
            "arbitration winner and retained loser",
        )
        swapped = self.run(
            "arbitration-release-order",
            {**arb_settings, "**.sender.releasePriority": "1", "**.other.releasePriority": "-1"},
        )
        require(outcomes(arb) == outcomes(swapped), "release order changed protocol outcomes")
        first_boundary = events(healthy, "frame_wire")[0]["time_ns"]
        boundary = self.run(
            "release-at-boundary", {"**.other.frameSpecs": f"0x124,0,{first_boundary},1,aa"}
        )
        require(
            any(
                r["ecu"] == "Chassis_ECU" and r["time_ns"] == first_boundary
                for r in events(boundary, "tx_attempt")
            ),
            "release at free boundary delayed or skipped",
        )
        pressure = self.run(
            "queue-pressure",
            {
                "**.bus.maxQueueDepth": "2",
                "**.sender.frameSpecs": "0x123,0,0,1,55;0x124,0,0,1,aa;0x125,0,0,1,ff",
            },
        )
        rejected = events(pressure, "tx_queue_reject")
        require(
            len(rejected) == 1 and len(events(pressure, "tx_success")) == 2,
            "bounded queue admission",
        )
        require(
            rejected[0]["frame_uid"] not in {r["frame_uid"] for r in events(pressure, "rx_accept")},
            "rejected frame delivered",
        )
        identical = self.run("identical-same-id", {"**.other.frameSpecs": "0x123,0,0,1,55"})
        require(
            len(events(identical, "tx_success")) == 4 and not events(identical, "bit_error"),
            "identical simultaneous transmitters complete independently without errors",
        )
        first = min(row["time_ns"] for row in events(identical, "rx_accept"))
        simultaneous = [row for row in events(identical, "rx_accept") if row["time_ns"] == first]
        require(
            len(simultaneous) == 3
            and all(not row["frame_uid"] and not row["source_ecu"] for row in simultaneous),
            "coincident transmitters must not be reported as a unique authenticated source",
        )
        conflict = self.run(
            "same-id-independent-errors",
            {"**.other.frameSpecs": "0x123,0,0,1,aa"},
        )
        require(
            events(conflict, "bit_error") and events(conflict, "retry_scheduled"),
            "same-ID streams interact through bits and retry, not metadata rejection",
        )
        self.run(
            "bad-initial-state",
            {"**.bus.initialCounters": "Powertrain_ECU,-1,0"},
            "initialCounters requires",
        )
        self.run(
            "bus-off-sample-rejected",
            {"**.fixture.enabled": "true", "**.bus.initialCounters": "Chassis_ECU,256,0"},
            "sample_override requires",
        )

    def check_controller_policies(self, healthy):
        explicit = self.run(
            "explicit-default-policies",
            {
                "**.bus.controllerPolicies": ";".join(
                    f"{node},retry,ack,disabled" for node in NODES
                ),
            },
        )
        require(outcomes(explicit) == outcomes(healthy), "explicit defaults changed outcomes")

        once = self.run(
            "one-shot-error",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.bus.controllerPolicies": "Powertrain_ECU,one_shot,ack,disabled",
            },
        )
        failed = events(once, "tx_failed")
        require(
            len(failed) == 1 and failed[0]["reason"] == "one_shot_error",
            "one-shot errors require an explicit terminal outcome",
        )
        require(
            not events(once, "retry_scheduled") and len(events(once, "tx_success")) == 2,
            "one-shot drops the failed request but preserves later application traffic",
        )
        require(
            failed[0]["tec_after"] == 8 and events(once, "node_recovered"),
            "one-shot retains normal confinement and recovery",
        )

        arbitration = self.run(
            "one-shot-arbitration",
            {
                "**.other.frameSpecs": "0x100,0,0,1,aa",
                "**.bus.controllerPolicies": "Powertrain_ECU,one_shot,ack,disabled",
            },
        )
        lost = events(arbitration, "tx_failed")[0]
        require(
            lost["reason"] == "one_shot_arbitration_lost" and lost["tec_after"] == 0,
            "one-shot arbitration loss drops the request without a counter penalty",
        )
        require(
            lost["frame_uid"] not in {r["frame_uid"] for r in events(arbitration, "tx_success")},
            "one-shot arbitration loser was retried",
        )

        def ack_policies(gateway):
            return ";".join(
                f"{node},{'one_shot' if node == NODES[0] else 'retry'},"
                f"{'ack' if node == 'ActuatorGateway' and gateway else 'no_ack'},disabled"
                for node in NODES
            )

        settings = {"**.bus.initialCounters": "Powertrain_ECU,128,0"}
        no_ack = self.run(
            "per-node-no-ack",
            {
                **settings,
                "**.bus.controllerPolicies": ack_policies(False),
            },
        )
        require(
            len(events(no_ack, "ack_error")) == 3 and len(events(no_ack, "rx_accept")) == 12,
            "ACK suppression must not disable valid reception",
        )
        require(
            not events(no_ack, "tx_success") and not events(no_ack, "retry_scheduled"),
            "one-shot missing ACK cannot succeed or retry",
        )
        only_gateway = self.run(
            "gateway-only-ack",
            {
                **settings,
                "**.bus.controllerPolicies": ack_policies(True),
            },
        )
        require(
            len(events(only_gateway, "tx_success")) == 3 and not events(only_gateway, "ack_error"),
            "one ACK-enabled receiver is sufficient",
        )
        global_off = self.run(
            "global-ack-disable",
            {
                **settings,
                "**.bus.controllerPolicies": ack_policies(True),
                "**.bus.ackEnabled": "false",
            },
        )
        require(
            len(events(global_off, "ack_error")) == 3, "global ACK disable remains authoritative"
        )

        for name, policy in (
            ("duplicate", "Powertrain_ECU,retry,ack,manual;Powertrain_ECU,retry,ack,manual"),
            ("unknown", "Unknown,retry,ack,manual"),
            ("invalid", "Powertrain_ECU,maybe,ack,manual"),
        ):
            self.run(
                f"bad-policy-{name}",
                {"**.bus.controllerPolicies": policy},
                "controllerPolicies requires",
            )

        reset = {
            "**.bus.initialCounters": "Powertrain_ECU,256,0",
            "**.fixture.resetSpecs": "500001,Powertrain_ECU",
        }
        disabled = self.run("reset-disabled", reset)
        require(
            len(events(disabled, "controller_reset_rejected")) == 1
            and not events(disabled, "tx_success"),
            "default policy must retain bus-off",
        )
        healthy_reset = self.run(
            "reset-healthy-rejected",
            {
                "**.fixture.resetSpecs": "500001,Powertrain_ECU",
                "**.bus.controllerPolicies": "Powertrain_ECU,retry,ack,manual",
            },
        )
        require(
            events(healthy_reset, "controller_reset_rejected")[0]["reason"] == "not_bus_off"
            and len(events(healthy_reset, "tx_success")) == 3,
            "manual reset cannot change a healthy controller",
        )
        manual = self.run(
            "manual-reset",
            {
                **reset,
                "**.bus.controllerPolicies": "Powertrain_ECU,retry,ack,manual",
            },
        )
        restored = events(manual, "controller_reset")[0]
        require(
            restored["tec_before"] == 256
            and restored["tec_after"] == 0
            and restored["time_ns"] == 500001,
            "idle manual reset clears counters exactly once",
        )
        require(
            len(events(manual, "tx_success")) == 2
            and all(r["time_ns"] >= 1000000 for r in events(manual, "tx_attempt")),
            "reset must allow new traffic without resurrecting blocked requests",
        )

        deferred = self.run(
            "reset-waits-for-idle",
            {
                **reset,
                "**.fixture.resetSpecs": "450001,Powertrain_ECU;460001,Powertrain_ECU",
                "**.other.frameSpecs": "0x100,0,400000,8,0000000000000000",
                "**.bus.controllerPolicies": "Powertrain_ECU,retry,ack,manual",
            },
        )
        require(
            len(events(deferred, "controller_reset")) == 1
            and len(events(deferred, "controller_reset_rejected")) == 1,
            "a duplicate pending reset must not reinitialize twice",
        )
        finished = events(deferred, "frame_wire", "Chassis_ECU")[0]["time_ns"]
        require(
            events(deferred, "controller_reset")[0]["time_ns"] >= finished,
            "reset must wait until the existing frame has finished",
        )
        require(
            not [
                r
                for r in events(deferred, "rx_accept", "Powertrain_ECU")
                if r["time_ns"] < finished
            ],
            "reset node joined an in-progress frame",
        )

    def check_recovery_and_completion(self):
        # One whole-bit observation fault; no extra bus participant or driver.
        late = self.run(
            "last-eof-transmitter",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.fixture.faultAt": "104001ns",
            },
        )
        first_uid = events(late, "tx_attempt")[0]["frame_uid"]
        first_accepts = [
            r
            for r in events(late, "rx_accept")
            if r["attempt"] == 1 and r["frame_uid"] == first_uid
        ]
        errors = events(late, "bit_error", "Powertrain_ECU")
        require(
            len(first_accepts) == 4 and all(r["time_ns"] == 102002 for r in first_accepts),
            "receivers accept at EOF bit six before the late transmitter fault",
        )
        require(
            errors[0]["time_ns"] == 104002 and errors[0]["tec_after"] == 8,
            "transmitter rejects only at the seventh EOF sample",
        )
        require(
            not [
                r
                for r in events(late, "tx_success")
                if r["attempt"] == 1 and r["frame_uid"] == first_accepts[0]["frame_uid"]
            ],
            "late failure must not turn into transmit success",
        )
        require(
            any(
                r["frame_uid"] == first_accepts[0]["frame_uid"] and r["attempt"] == 2
                for r in events(late, "rx_accept")
            ),
            "accepted first copy persists and retry can produce another accepted copy",
        )
        reverse = self.run(
            "last-eof-reversed",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.fixture.faultAt": "104001ns",
                "**.bus.ecuNames": ",".join(reversed(NODES)),
            },
        )
        require(
            outcomes(late) == outcomes(reverse), "late completion depends on node iteration order"
        )

        recovering = self.run(
            "recovery-flag-bit-error",
            {
                "**.fixture.enabled": "true",
                "**.fixture.sampleSpecs": "34001,Chassis_ECU,1;36001,Chassis_ECU,0",
            },
        )
        transition = [
            r for r in events(recovering, "recovery_transition") if r["reason"] == "flag_bit_error"
        ]
        require(
            len(transition) == 1
            and (transition[0]["rec_before"], transition[0]["rec_after"]) == (1, 9),
            "active-flag mismatch increments receiver REC by eight",
        )
        require(
            events(recovering, "tx_success"), "restarted flag must eventually recover and retry"
        )

        delimiter = self.run(
            "recovery-delimiter-error",
            {
                "**.fixture.enabled": "true",
                "**.fixture.sampleSpecs": "34001,Chassis_ECU,1;62001,Chassis_ECU,1",
            },
        )
        transition = [
            r
            for r in events(delimiter, "recovery_transition")
            if r["reason"] == "delimiter_form_error"
        ]
        require(
            transition and transition[0]["rec_after"] - transition[0]["rec_before"] == 1,
            "middle delimiter disturbance increments REC and restarts error signaling",
        )
        require(events(delimiter, "tx_success"), "delimiter restart must recover and retry")

        overload = self.run(
            "normal-intermission-overload",
            {
                "**.fixture.enabled": "true",
                "**.fixture.faultAt": "106001ns",
            },
        )
        require(
            events(overload, "overload_started") and len(events(overload, "tx_success")) == 3,
            "intermission overload delays admission without invalidating successful traffic",
        )
        require(
            not events(overload, "receiver_error") and not events(overload, "bit_error"),
            "ordinary overload initiation must not increment error counters",
        )

        arbitration = self.run(
            "arbitration-stuff-exception",
            {
                "**.fixture.enabled": "true",
                "**.fixture.ecu": '"Powertrain_ECU"',
                "**.fixture.faultAt": "10001ns",
                "**.sender.frameSpecs": "0x000,1000000,0,1,55",
            },
        )
        error = events(arbitration, "bit_error", "Powertrain_ECU")[0]
        require(
            error["reason"] == "arbitration_stuff_error" and error["tec_after"] == 0,
            "arbitration stuff exception is classified locally without a TEC increase",
        )
        require(events(arbitration, "tx_success"), "arbitration stuff error must recover and retry")

        samples = ["34001,Powertrain_ECU,1"] + [
            f"{at},Powertrain_ECU,1" for at in range(36001, 62002, 2000)
        ]
        busoff = self.run(
            "bus-off-during-recovery",
            {
                "**.fixture.enabled": "true",
                "**.fixture.sampleSpecs": ";".join(samples),
                "**.bus.initialCounters": "Powertrain_ECU,240,0",
            },
        )
        transition = [
            r
            for r in events(busoff, "recovery_transition")
            if r["reason"] == "extended_dominant_run"
        ]
        require(
            transition and (transition[0]["tec_before"], transition[0]["tec_after"]) == (248, 256),
            "long dominant recovery counts from observations and reaches bus-off",
        )
        require(
            len(events(busoff, "bus_off")) == 1 and not events(busoff, "tx_success"),
            "recovery bus-off immediately blocks all later transmit attempts",
        )
        require(
            any(
                r["reason"] == "pending_frame_removed" for r in events(busoff, "tx_blocked_bus_off")
            ),
            "recovery bus-off removes the already queued retry",
        )

    def check_digital_observation(self):
        off = ";".join(f"{node},256,0" for node in NODES)
        config = {
            "**.sender.frameSpecs": "0x123,0,10000000,1,55",
            "**.bus.initialCounters": off,
            "**.fixture.digitalSpecs": "10001,released,0,4;10001,driven,1,2",
            "**.bus.traceNodeSamples": "true",
        }
        driven = self.run("digital-idle-resolution", config)
        wire = [
            json.loads(line)
            for line in (self.output / "digital-idle-resolution/wire-observations.jsonl")
            .read_text()
            .splitlines()
        ]
        samples = [row for row in wire if row.get("event") == "wire_sample"]
        require(
            [(r["time_ns"], r["dominant"]) for r in samples]
            == [(10002, True), (12002, True), (14002, False), (16002, False)],
            "independent intervals resolve and expire on exact whole-bit boundaries",
        )
        require(
            len(events(driven, "node_sample")) == 4 * len(NODES),
            "every node samples once per bit, including bus-off isolation",
        )
        require(
            any(r.get("event") == "idle_span" and r["time_ns"] == 18001 for r in wire),
            "idle compression must leave an explicit timeline span",
        )
        self.run(
            "digital-mid-bit-rejected",
            {
                **config,
                "**.fixture.digitalSpecs": "10001,first,0,4;11001,second,1,1",
            },
            "whole-bit boundary",
        )
        self.run(
            "digital-budget-rejected",
            {
                **config,
                "**.bus.maxDigitalSources": "1",
            },
            "invalid, duplicate or oversized",
        )

        bits = "11101101110011111010101010101011100100111000100000000000"
        raw_config = {
            "**.sender.frameSpecs": "0x123,0,10000000,1,55",
            "**.fixture.digitalBits": bits,
        }
        raw = self.run("digital-raw-frame", raw_config)
        accepted = events(raw, "rx_accept")
        require(
            len(accepted) == len(NODES)
            and not events(raw, "tx_success")
            and all(r["can_id"] == 0x123 and r["payload_hex"] == "55" for r in accepted),
            "literal digital bits must be decoded locally without transmitter metadata",
        )
        require(
            all(r["frame_uid"] == "" for r in accepted),
            "unknown digital provenance must not be invented as an authenticated sender",
        )
        raw_off = self.run(
            "digital-raw-observer-off",
            {
                **raw_config,
                "**.observer.enabled": "false",
            },
        )
        require(outcomes(raw) == outcomes(raw_off), "observation changes raw digital outcomes")

        external = self.run(
            "digital-external-arbitration",
            {
                "**.sender.frameSpecs": "0x124,0,0,1,aa",
                "**.fixture.digitalBits": bits,
                "**.fixture.digitalStartNs": "1",
            },
        )
        received = [r for r in events(external, "rx_accept") if r["can_id"] == 0x123]
        require(
            len(received) == len(NODES) and all(not r["frame_uid"] for r in received),
            "an independent source can win arbitration without inheriting a losing node's identity",
        )
        success = events(external, "tx_success")
        require(
            len(success) == 1 and success[0]["can_id"] == 0x124 and success[0]["attempt"] == 2,
            "registered arbitration loser retains its queued frame and retries after the digital frame",
        )

        observed = self.run(
            "local-observation-trace",
            {
                "**.fixture.enabled": "true",
                "**.bus.traceNodeSamples": "true",
            },
        )
        changed = [
            r
            for r in events(observed, "node_sample")
            if r["observed_dominant"] != r["resolved_dominant"]
        ]
        require(
            len(changed) == 1
            and changed[0]["ecu"] == "Chassis_ECU"
            and changed[0]["time_ns"] == 34002,
            "local observation is recorded separately from intended drive and resolved wire",
        )

        active_wire = [
            json.loads(line)
            for line in (self.output / "active-receiver/wire-observations.jsonl")
            .read_text()
            .splitlines()
        ]
        recorded = {r["time_ns"] for r in active_wire if r.get("event") == "wire_sample"}
        active_trace = [
            json.loads(line)
            for line in (self.output / "active-receiver/events.jsonl").read_text().splitlines()
        ]
        require(
            all(r["time_ns"] in recorded for r in events(active_trace, "error_recovery_bit")),
            "passive wire history must include every recovery sample",
        )

    def check_original(self):
        original = self.run("original-baseline", original=True)
        require(
            len(events(original, "tx_success")) == 245
            and len(events(original, "rx_accept")) == 980,
            "original healthy frame counts changed",
        )
        original_pressure = self.run(
            "original-queue-pressure", {"**.bus.maxQueueDepth": "2"}, original=True
        )
        require(
            len(events(original_pressure, "tx_success")) == 181
            and len(events(original_pressure, "tx_queue_reject")) == 70,
            "original pressure counts changed",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--omnet-root",
        type=Path,
        default=Path(os.environ.get("OMNETPP_ROOT", ROOT / ".tools/omnetpp-6.0.2")),
    )
    parser.add_argument("--output", type=Path, default=ROOT / "results/can-stages12")
    args = parser.parse_args()
    omnet = args.omnet_root.resolve()
    env = dict(
        os.environ,
        PATH=f"{omnet / 'bin'}:{os.environ['PATH']}",
        LD_LIBRARY_PATH=f"{omnet / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}",
    )
    with tempfile.TemporaryDirectory(prefix="can-stages12-build-") as folder:
        source = Path(folder) / "src"
        shutil.copytree(
            ROOT / "omnet/src",
            source,
            ignore=shutil.ignore_patterns(
                "out", "Makefile", "canlab", "CosimBridge.cc", "BitDriverAttack.cc"
            ),
        )
        shutil.copy2(ROOT / "tests/omnet/stage12/Stage12Fixture.cc", source / "apps")
        for command in (
            [str(omnet / "bin/opp_makemake"), "-f", "--deep", "-u", "Cmdenv", "-o", "canlab"],
            ["make", "-j4", "MODE=release"],
        ):
            subprocess.run(command, cwd=source, env=env, check=True)
        Checks(source / "canlab", env, args.output.resolve()).verify()
    print(f"Stage 1-2 checks passed; results: {args.output}")


if __name__ == "__main__":
    main()
