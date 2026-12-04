"""Python STEP3 observer for the native A4 bit-banger error-injection node.

Pair with OMNeT++ running ``./scripts/run_cosim.sh -c A4BitBangerBrake``:

    python3 carla_omnet_bridge.py --rendering --throttle 0.7 --brake 1.0 --steer 0.0 \
        --attack-controller attacks.a4_error_injection:A4Observer --max-ticks 300
"""

from __future__ import annotations

import json
import os

from attack_controller import AttackController
from can_cosim import NANOSECONDS, NodeWindowResult

DEFAULT_TARGET_CAN_ID = 0x601  # BRAKE (Chassis_ECU)
DEFAULT_VICTIM_ECU = "Chassis_ECU"


class A4Observer(AttackController):
    """Observe protocol-level A4 error injection and victim error confinement in STEP3 mode."""

    def __init__(
        self,
        target_can_id: int | None = None,
        victim_ecu: str | None = None,
        emit_json: bool = True,
    ) -> None:
        super().__init__()
        if target_can_id is None:
            env_id = os.environ.get("A4_TARGET_CAN_ID")
            target_can_id = int(env_id, 0) if env_id else DEFAULT_TARGET_CAN_ID
        if victim_ecu is None:
            victim_ecu = os.environ.get("A4_VICTIM_ECU", DEFAULT_VICTIM_ECU)

        self.target_can_id = target_can_id
        self.victim_ecu = victim_ecu
        self.emit_json = emit_json

        self.bit_errors = 0
        self.receiver_errors = 0
        self.bus_off_events = 0
        self.blocked_bus_off_events = 0
        self.target_deliveries = 0
        self.dropped_observations = 0
        self.peak_tec = 0
        self.peak_rec = 0
        self.victim_state = "error_active"
        self.first_error_ns: int | None = None
        self.bus_off_ns: int | None = None

    def _emit(self, record: dict) -> None:
        if self.emit_json:
            print(json.dumps(record), flush=True)

    def on_result(self, result: NodeWindowResult) -> None:
        self.dropped_observations += result.dropped_observations
        window_bit_errors = 0
        window_receiver_errors = 0
        window_blocked = 0
        previous_state = self.victim_state

        for delivery in result.deliveries:
            if delivery.can_id == self.target_can_id:
                self.target_deliveries += 1

        for obs in result.observations:
            if obs.event.startswith("wire_"):
                continue

            if obs.ecu == self.victim_ecu:
                self.peak_tec = max(self.peak_tec, obs.tec)
                self.peak_rec = max(self.peak_rec, obs.rec)
                if obs.state != "-":
                    self.victim_state = obs.state

            if obs.event == "bit_error" and (
                obs.ecu == self.victim_ecu or obs.can_id == self.target_can_id
            ):
                self.bit_errors += 1
                window_bit_errors += 1
                if self.first_error_ns is None:
                    self.first_error_ns = obs.time_ns
            elif obs.event == "receiver_error" and obs.can_id == self.target_can_id:
                self.receiver_errors += 1
                window_receiver_errors += 1
            elif obs.event == "bus_off" and obs.ecu == self.victim_ecu:
                self.bus_off_events += 1
                if self.bus_off_ns is None:
                    self.bus_off_ns = obs.time_ns
                self._emit(
                    {
                        "type": "a4_bus_off",
                        "time_ns": obs.time_ns,
                        "sim_time": obs.time_ns / NANOSECONDS,
                        "ecu": obs.ecu,
                        "can_id": obs.can_id,
                        "tec": obs.tec,
                        "rec": obs.rec,
                        "state": obs.state,
                        "total_bit_errors": self.bit_errors,
                        "dropped_observations": result.dropped_observations,
                    }
                )
            elif obs.event == "tx_blocked_bus_off" and obs.ecu == self.victim_ecu:
                self.blocked_bus_off_events += 1
                window_blocked += 1

        if (
            window_bit_errors
            or window_receiver_errors
            or window_blocked
            or self.victim_state != previous_state
        ):
            self._emit(
                {
                    "type": "a4_window_summary",
                    "target_ns": result.target_ns,
                    "sim_time": result.target_ns / NANOSECONDS,
                    "victim_ecu": self.victim_ecu,
                    "target_can_id": self.target_can_id,
                    "window_bit_errors": window_bit_errors,
                    "window_receiver_errors": window_receiver_errors,
                    "window_blocked_bus_off": window_blocked,
                    "total_bit_errors": self.bit_errors,
                    "peak_tec": self.peak_tec,
                    "victim_state": self.victim_state,
                    "dropped_observations": result.dropped_observations,
                }
            )
