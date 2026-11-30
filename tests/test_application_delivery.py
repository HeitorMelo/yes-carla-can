"""Application rejection must not retract CAN acceptance or refresh controls."""

import json
from pathlib import Path

import cantools
from cantools.database.errors import DecodeError
import pytest

from can_cosim import Delivery
from can_vehicle_signals import CONTROL_SIGNALS
from phase1_bridge import Phase1Bridge

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def bridge():
    bridge = Phase1Bridge.__new__(Phase1Bridge)
    bridge.db = cantools.database.load_file(str(ROOT / "data/carla_multi_ecu.dbc"))
    bridge.controls = {b.attribute: b.fallback for b in CONTROL_SIGNALS.values()}
    bridge._last_control_ns = {b.can_id: None for b in CONTROL_SIGNALS.values()}
    return bridge


def delivery(can_id=0x600, payload=b"\xff\0\0\0"):
    return Delivery(100002, 0, can_id, payload, "Powertrain_ECU", "ActuatorGateway", "frame", 1)


@pytest.mark.parametrize(
    "frame,reason",
    [
        (delivery(0x123), "unknown_can_id"),
        (delivery(payload=b"\xff"), "payload_length_mismatch"),
        (delivery(payload=b"\xff\0\0\0\0"), "payload_length_mismatch"),
    ],
)
def test_unexpected_frame_is_rejected_without_refresh(bridge, capsys, frame, reason):
    before = bridge.controls.copy(), bridge._last_control_ns.copy()
    assert bridge.receive_delivery(frame, 20_000_000) is False
    assert (bridge.controls, bridge._last_control_ns) == before
    event = json.loads(capsys.readouterr().out)
    assert event["type"] == "application_reject" and event["reason"] == reason
    assert event["accepted_ns"] == frame.accepted_ns
    assert event["payload_hex"] == frame.payload.hex()


@pytest.mark.parametrize("kind", ["decode", "nonfinite", "range", "missing_control"])
def test_decoded_contract_failures_do_not_change_controls(bridge, capsys, monkeypatch, kind):
    message = bridge.db.get_message_by_frame_id(0x600)
    if kind == "decode":

        def decode(*args, **kwargs):
            raise DecodeError("invalid selector")

        monkeypatch.setattr(message, "decode", decode)
        reason = "payload_decode_error"
    else:
        values = {"THROTTLE_signal": float("nan") if kind == "nonfinite" else 256}
        if kind == "missing_control":
            values = {}
        monkeypatch.setattr(message, "decode", lambda *args, **kwargs: values)
        reason = {
            "nonfinite": "nonfinite_signal",
            "range": "signal_out_of_range",
            "missing_control": "invalid_control_signal",
        }[kind]
    before = bridge.controls.copy(), bridge._last_control_ns.copy()
    assert not bridge.receive_delivery(delivery(), 20_000_000)
    assert (bridge.controls, bridge._last_control_ns) == before
    assert json.loads(capsys.readouterr().out)["reason"] == reason


def test_valid_control_after_rejected_frame_still_applies(bridge):
    from types import SimpleNamespace

    bridge.network_ns = 0
    bridge.frame_releases = lambda now, target: []
    requests = []
    bridge.sync = SimpleNamespace(
        send_string=requests.append,
        recv_string=lambda: "OK2 20000000\n"
        "RX 100002 0 291 00 Powertrain_ECU ActuatorGateway unknown 1\n"
        "RX 200002 0 1536 ff000000 Powertrain_ECU ActuatorGateway valid 1\n",
    )
    bridge.step(0, 20_000_000)
    assert bridge.network_ns == 20_000_000
    assert bridge.controls["throttle"] == 1
    assert bridge._last_control_ns[0x600] == 200002


def test_unknown_source_is_not_an_application_rejection(bridge):
    frame = Delivery(100002, -1, 0x600, b"\xff\0\0\0", "-", "ActuatorGateway", "-", 0)
    assert bridge.receive_delivery(frame, 20_000_000)
    assert bridge.controls["throttle"] == 1


def test_boolean_controls_reject_nonboolean_wire_values(bridge, capsys):
    assert not bridge.receive_delivery(delivery(0x603, b"\x02"), 20_000_000)
    assert bridge._last_control_ns[0x603] is None
    assert json.loads(capsys.readouterr().out)["reason"] == "invalid_control_signal"
    assert bridge.receive_delivery(delivery(0x603, b"\x01"), 20_000_000)
    assert bridge.controls["reverse"] is True


def test_control_mapping_mismatch_does_not_refresh(bridge, capsys, monkeypatch):
    message = bridge.db.get_message_by_frame_id(0x600)
    monkeypatch.setattr(message, "name", "BRAKE")
    assert not bridge.receive_delivery(delivery(), 20_000_000)
    assert bridge._last_control_ns[0x600] is None
    assert json.loads(capsys.readouterr().out)["reason"] == "control_mapping_mismatch"
