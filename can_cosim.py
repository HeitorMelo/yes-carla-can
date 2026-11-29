"""Integer-time release scheduling and the versioned CAN co-simulation protocol.

No CARLA or transport dependency. Payload values are held from the CARLA
snapshot at the beginning of a window; their release times retain DBC cadence.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re

NANOSECONDS = 1_000_000_000
MAX_REQUEST_BYTES = 65535
MAX_FRAMES = 4096


def nanoseconds(seconds: float) -> int:
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("simulation time must be finite and nonnegative")
    value = round(seconds * NANOSECONDS)
    if value > 2**63 - 1:
        raise ValueError("simulation time exceeds the protocol range")
    return value


@dataclass(frozen=True)
class FrameRelease:
    time_ns: int
    ecu: str
    can_id: int
    payload: bytes
    uid: str

    def line(self) -> str:
        return (
            f"FRAME {self.time_ns} {self.ecu} {self.can_id} {self.payload.hex() or '-'} {self.uid}"
        )


@dataclass(frozen=True)
class Delivery:
    accepted_ns: int
    released_ns: int
    can_id: int
    payload: bytes
    source: str
    receiver: str
    uid: str
    attempt: int


@dataclass
class MessageTimer:
    message: object
    period_ns: int | None
    next_ns: int | None = 0


class ReleaseSchedule:
    def __init__(self, messages, producers):
        self.producers = producers
        self.timers = []
        self.last_target = -1
        for message in messages:
            cycle = message.cycle_time
            period = nanoseconds(cycle / 1000) if cycle and cycle > 0 else None
            if period == 0:
                raise ValueError("message periods must be at least one nanosecond")
            self.timers.append(MessageTimer(message, period))

    def through(self, target_ns, encode):
        if target_ns < self.last_target:
            raise ValueError("release windows cannot move backwards")
        releases = []
        for timer in self.timers:
            if timer.next_ns is None or timer.next_ns > target_ns:
                continue
            message = timer.message
            payload = bytes(encode(message))
            ecu = self.producers[message.frame_id]
            while timer.next_ns is not None and timer.next_ns <= target_ns:
                if len(releases) >= MAX_FRAMES:
                    raise ValueError("too many releases in one step; reduce the step duration")
                uid = f"{ecu}:{message.frame_id}:{timer.next_ns}"
                releases.append(FrameRelease(timer.next_ns, ecu, message.frame_id, payload, uid))
                timer.next_ns = timer.next_ns + timer.period_ns if timer.period_ns else None
        self.last_target = target_ns
        return sorted(releases, key=lambda frame: (frame.time_ns, frame.can_id, frame.ecu))


def valid_token(value):
    return re.fullmatch(r"[A-Za-z0-9_.:-]{1,128}", value) is not None


def step_request(now_ns, target_ns, frames):
    if not (
        isinstance(now_ns, int)
        and isinstance(target_ns, int)
        and 0 <= now_ns < target_ns <= 2**63 - 1
    ):
        raise ValueError("step target must advance the integer simulation clock")
    if len(frames) > MAX_FRAMES:
        raise ValueError("too many frame releases")
    for frame in frames:
        if not (
            isinstance(frame.time_ns, int)
            and now_ns <= frame.time_ns <= target_ns
            and 0 <= frame.can_id <= 0x7FF
            and len(frame.payload) <= 8
            and valid_token(frame.ecu)
            and valid_token(frame.uid)
        ):
            raise ValueError("frame release or fields are outside their bounds")
    request = "\n".join([f"STEP2 {target_ns}", *(frame.line() for frame in frames)])
    if len(request.encode()) > MAX_REQUEST_BYTES:
        raise ValueError("step request exceeds transport limit; reduce the step duration")
    return request


def step_response(response, now_ns, target_ns):
    lines = response.splitlines()
    if not lines or lines[0] != f"OK2 {target_ns}":
        raise ValueError("response does not match the requested simulation boundary")
    deliveries = []
    for line in lines[1:]:
        fields = line.split()
        if len(fields) != 9 or fields[0] != "RX":
            raise ValueError("invalid timestamped delivery")
        _, accepted, released, can_id, payload, source, receiver, uid, attempt = fields
        delivery = Delivery(
            int(accepted),
            int(released),
            int(can_id),
            bytes.fromhex(payload) if payload != "-" else b"",
            source,
            receiver,
            uid,
            int(attempt),
        )
        known_release = 0 <= delivery.released_ns <= delivery.accepted_ns
        unknown_release = (
            delivery.released_ns == -1 and delivery.source == "-" and delivery.uid == "-"
        )
        if not (
            (known_release or unknown_release)
            and delivery.accepted_ns <= target_ns
            and now_ns <= delivery.accepted_ns
            and 0 <= delivery.can_id <= 0x7FF
            and len(delivery.payload) <= 8
            and delivery.attempt >= 0
            and all(
                valid_token(token) for token in (delivery.source, delivery.receiver, delivery.uid)
            )
        ):
            raise ValueError("delivery timestamps or frame fields are outside their bounds")
        deliveries.append(delivery)
    if any(a.accepted_ns > b.accepted_ns for a, b in zip(deliveries, deliveries[1:])):
        raise ValueError("deliveries are not in simulation-time order")
    return deliveries
