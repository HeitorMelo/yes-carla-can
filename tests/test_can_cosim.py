"""Protocol time and periodic release properties, independent of a CARLA server."""

from types import SimpleNamespace

import pytest

from can_cosim import (
    Delivery,
    FrameRelease,
    ReleaseSchedule,
    nanoseconds,
    step_request,
    step_response,
)


def message(can_id=0x123, period_ms=7):
    return SimpleNamespace(frame_id=can_id, cycle_time=period_ms)


def test_release_cadence_does_not_depend_on_windows():
    messages = [message(), message(0x124, 11)]
    producers = {0x123: "Powertrain_ECU", 0x124: "Chassis_ECU"}
    coarse = ReleaseSchedule(messages, producers).through(100_000_000, lambda _: b"\x55")
    schedule = ReleaseSchedule(messages, producers)
    fine = []
    for target in range(1_000_000, 100_000_001, 1_000_000):
        fine.extend(schedule.through(target, lambda _: b"\x55"))
    assert fine == coarse
    assert [f.time_ns for f in fine if f.can_id == 0x123] == list(range(0, 100_000_001, 7_000_000))
    assert len({f.uid for f in fine}) == len(fine)


def test_release_at_previous_boundary_is_not_submitted_twice():
    schedule = ReleaseSchedule([message(period_ms=1)], {0x123: "Powertrain_ECU"})
    assert [f.time_ns for f in schedule.through(1_000_000, lambda _: b"x")] == [0, 1_000_000]
    assert schedule.through(1_000_001, lambda _: b"x") == []
    assert [f.time_ns for f in schedule.through(2_000_000, lambda _: b"x")] == [2_000_000]


def test_exact_release_and_acceptance_survive_protocol():
    frame = FrameRelease(123, "Powertrain_ECU", 0x123, b"\x55", "frame:123")
    assert (
        step_request(0, 200_000, [frame])
        == "STEP2 200000\nFRAME 123 Powertrain_ECU 291 55 frame:123"
    )
    reply = "OK2 200000\nRX 102125 123 291 55 Powertrain_ECU ActuatorGateway frame:123 2\n"
    assert step_response(reply, 0, 200_000) == [
        Delivery(102125, 123, 291, b"\x55", "Powertrain_ECU", "ActuatorGateway", "frame:123", 2)
    ]


@pytest.mark.parametrize(
    "response",
    [
        "OK",
        "OK2 200001",
        "OK2 200000\nRX 1",
        "OK2 200000\nRX 200001 0 291 55 p a f 1",
        "OK2 200000\nRX 10 11 291 55 p a f 1",
        "OK2 200000\nRX -1 0 291 55 p a f 1",
        "OK2 200000\nRX 10 0 2048 55 p a f 1",
        "OK2 200000\nRX 10 0 291 55 p a f -1",
        "OK2 200000\nRX 10 0 291 z p a f 1",
        "OK2 200000\nRX 10 0 291 55 p a f 1\nRX 9 0 291 55 p a g 1",
    ],
)
def test_invalid_precise_reply_is_rejected(response):
    with pytest.raises(ValueError):
        step_response(response, 0, 200_000)


@pytest.mark.parametrize("seconds", [-1, float("nan"), float("inf"), 1e20])
def test_invalid_clock_is_rejected(seconds):
    with pytest.raises(ValueError):
        nanoseconds(seconds)


def test_zero_length_frame_and_window_bounds():
    frame = FrameRelease(0, "Powertrain_ECU", 0x123, b"", "empty")
    assert "291 - empty" in step_request(0, 1, [frame])
    assert step_response("OK2 1\nRX 1 0 291 - p a empty 1", 0, 1)[0].payload == b""
    with pytest.raises(ValueError):
        step_request(1, 1, [])
    with pytest.raises(ValueError):
        step_request(1, 2, [frame])


def test_release_budget_is_bounded():
    schedule = ReleaseSchedule([message(period_ms=0.001)], {0x123: "Powertrain_ECU"})
    with pytest.raises(ValueError, match="too many releases"):
        schedule.through(10_000_000, lambda _: b"x")


def test_nonperiodic_messages_have_one_startup_release():
    schedule = ReleaseSchedule([message(period_ms=None)], {0x123: "Powertrain_ECU"})
    assert len(schedule.through(1, lambda _: b"x")) == 1
    assert schedule.through(100, lambda _: b"x") == []
    with pytest.raises(ValueError, match="backwards"):
        schedule.through(50, lambda _: b"x")


def test_unknown_raw_provenance_remains_explicit():
    result = step_response("OK2 100\nRX 99 -1 291 55 - ActuatorGateway - 0", 0, 100)
    assert result[0].released_ns == -1 and result[0].uid == "-"
