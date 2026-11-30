"""Check the live runner's schedule and source-gap behavior without a server."""

from types import SimpleNamespace

import pytest


@pytest.fixture
def live_module():
    for name in ("carla", "cantools", "pygame", "zmq"):
        pytest.importorskip(name)
    from tools import check_live_carla

    return check_live_carla


@pytest.mark.parametrize(
    "seconds,phase,throttle,brake",
    [
        (0, "settle", 0, 1),
        (2, "accelerate", 0.45, 0),
        (6, "steer", 0.45, 0),
        (7, "straight", 0.45, 0),
        (8, "throttle_gap", 0.45, 0),
        (10, "resume", 0.35, 0),
        (12, "brake", 0, 1),
    ],
)
def test_live_scenario_boundaries(live_module, seconds, phase, throttle, brake):
    assert live_module.scenario(seconds * 1_000_000_000)[:3] == (phase, throttle, brake)


def test_source_gap_keeps_other_messages_and_consumes_deadlines(live_module):
    from can_cosim import FrameRelease

    bridge = live_module.LiveCheck.__new__(live_module.LiveCheck)
    bridge.sent = {}
    throttle = lambda t: FrameRelease(t, "Powertrain_ECU", 0x600, b"a", str(t))
    brake = FrameRelease(8_000_000_000, "Chassis_ECU", 0x601, b"b", "brake")
    frames = [
        throttle(7_900_000_000),
        throttle(8_000_000_000),
        brake,
        throttle(9_900_000_000),
        throttle(10_000_000_000),
    ]
    calls = []
    bridge.releases = SimpleNamespace(through=lambda target, encode: calls.append(target) or frames)
    submitted = bridge.frame_releases(7_900_000_000, 10_000_000_000)
    assert calls == [10_000_000_000]
    assert submitted == [frames[0], brake, frames[-1]]
    assert set(bridge.sent) == {f.uid for f in submitted}


def test_live_harness_records_application_rejection_without_decode_crash(live_module, capsys):
    import cantools
    from can_cosim import Delivery, FrameRelease

    bridge = live_module.LiveCheck.__new__(live_module.LiveCheck)
    bridge.db = cantools.database.load_file(str(live_module.ROOT / "data/carla_multi_ecu.dbc"))
    bridge.sent = {"unknown-id": FrameRelease(0, "Powertrain_ECU", 0x123, b"\x55", "unknown-id")}
    bridge.received = set()
    bridge.failures = []
    bridge.failure_count = 0
    bridge.message_counts = {}
    frame = Delivery(
        100002, 0, 0x123, b"\x55", "Powertrain_ECU", "ActuatorGateway", "unknown-id", 1
    )
    assert bridge.receive_delivery(frame, 20_000_000) is False
    assert bridge.failure_count == 1 and bridge.message_counts == {}
    assert '"reason": "unknown_can_id"' in capsys.readouterr().out
