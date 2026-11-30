"""Use the production CARLA coordinator with a deterministic world test double."""

import importlib
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest


@pytest.fixture
def coordinator(monkeypatch):
    # Timing logic must be checkable even without the optional transport/UI SDKs.
    for name in ("zmq", "carla", "pygame", "cantools"):
        if name not in sys.modules:
            try:
                importlib.import_module(name)
            except ImportError:
                monkeypatch.setitem(sys.modules, name, MagicMock())
    module = importlib.import_module("phase1_bridge")
    bridge = module.Phase1Bridge.__new__(module.Phase1Bridge)
    bridge._last_control_ns = {}
    return bridge


def test_controls_are_applied_after_the_vehicle_reaches_boundary(coordinator):
    calls = []
    snapshot = SimpleNamespace(frame=21, timestamp=SimpleNamespace(elapsed_seconds=10.02))
    coordinator.world = SimpleNamespace(
        tick=lambda: calls.append("tick") or 21,
        get_snapshot=lambda: snapshot,
    )
    coordinator.carla_origin = 10
    coordinator.carla_frame = 20
    coordinator.controls = {"brake": 1}
    coordinator._apply_surviving_controls = lambda now: calls.append(("apply", now))
    coordinator.advance_vehicle(20_000_000)
    assert calls == ["tick", ("apply", 20_000_000)]


def test_extra_or_missing_world_tick_is_rejected(coordinator):
    coordinator.carla_origin = 0
    coordinator.carla_frame = 0
    coordinator.world = SimpleNamespace(
        tick=lambda: 2,
        get_snapshot=lambda: SimpleNamespace(
            frame=2, timestamp=SimpleNamespace(elapsed_seconds=0.02)
        ),
    )
    with pytest.raises(RuntimeError, match="synchronous boundary"):
        coordinator.advance_vehicle(20_000_000)


def test_control_freshness_uses_acceptance_not_harvest(coordinator):
    from can_cosim import Delivery

    message = SimpleNamespace(
        name="BRAKE",
        length=1,
        signals=[],
        decode=lambda _, **kwargs: {"BRAKE_signal": 255},
    )
    coordinator.db = SimpleNamespace(get_message_by_frame_id=lambda _: message)
    coordinator.controls = {}
    coordinator._last_control_ns = {0x601: None}
    coordinator.receive_delivery(
        Delivery(102002, 0, 0x601, b"\xff", "Chassis_ECU", "ActuatorGateway", "frame", 1),
        20_000_000,
    )
    assert coordinator.controls["brake"] == 1
    assert coordinator._last_control_ns[0x601] == 102002


def test_control_expiry_uses_integer_acceptance_age(coordinator):
    from can_vehicle_signals import CONTROL_SIGNALS

    coordinator.delta_t = 0.02
    coordinator.controls = {
        binding.attribute: binding.fallback for binding in CONTROL_SIGNALS.values()
    }
    coordinator.controls["brake"] = 1.0
    coordinator._last_control_ns = {0x601: 100}

    def get_message(can_id):
        if can_id != 0x601:
            raise KeyError(can_id)
        return SimpleNamespace(cycle_time=100)

    coordinator.db = SimpleNamespace(get_message_by_frame_id=get_message)
    applied = []
    coordinator.vehicle = SimpleNamespace(
        apply_control=lambda control: applied.append(control.brake)
    )
    coordinator._apply_surviving_controls(200_000_100)
    coordinator._apply_surviving_controls(200_000_101)
    assert applied == [1.0, 0.0]
