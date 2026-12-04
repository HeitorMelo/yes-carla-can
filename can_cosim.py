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
MAX_NODE_COMMANDS = 128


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
                    raise ValueError("too many releases in one window; reduce the window duration")
                uid = f"{ecu}:{message.frame_id}:{timer.next_ns}"
                releases.append(FrameRelease(timer.next_ns, ecu, message.frame_id, payload, uid))
                timer.next_ns = timer.next_ns + timer.period_ns if timer.period_ns else None
        self.last_target = target_ns
        return sorted(releases, key=lambda frame: (frame.time_ns, frame.can_id, frame.ecu))


def valid_token(value):
    return re.fullmatch(r"[A-Za-z0-9_.:-]{1,128}", value) is not None


def window_request(now_ns, target_ns, frames):
    if not (
        isinstance(now_ns, int)
        and isinstance(target_ns, int)
        and 0 <= now_ns < target_ns <= 2**63 - 1
    ):
        raise ValueError("window target must advance the integer simulation clock")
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
        raise ValueError("window request exceeds transport limit; reduce the window duration")
    return request


def window_response(response, now_ns, target_ns):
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


@dataclass(frozen=True)
class NodeCommand:
    time_ns: int
    uid: str
    action: str
    can_id: int = 0
    payload: bytes = b""
    target: str = ""
    dominant: bool = False
    duration_bits: int = 0

    def line(self):
        if not (
            isinstance(self.time_ns, int)
            and 0 <= self.time_ns <= 2**63 - 1
            and valid_token(self.uid)
        ):
            raise ValueError("invalid node command time or UID")
        prefix = f"NODE {self.time_ns} {self.uid} {self.action}"
        if self.action == "SEND":
            if not (
                isinstance(self.can_id, int)
                and 0 <= self.can_id <= 0x7FF
                and isinstance(self.payload, bytes)
                and len(self.payload) <= 8
            ):
                raise ValueError("invalid node frame")
            return f"{prefix} {self.can_id} {self.payload.hex() or '-'}"
        if self.action in ("DRIVE", "LOCAL_SAMPLE"):
            if not isinstance(self.dominant, bool):
                raise ValueError("dominant must be a boolean")
            if self.action == "DRIVE":
                if not isinstance(self.duration_bits, int) or not 1 <= self.duration_bits <= 65536:
                    raise ValueError("invalid whole-bit interval")
                return f"{prefix} {int(self.dominant)} {self.duration_bits}"
            if not valid_token(self.target):
                raise ValueError("invalid local observation target")
            return f"{prefix} {self.target} {int(self.dominant)}"
        if self.action == "RESET":
            return prefix
        raise ValueError("unknown node action")


@dataclass(frozen=True)
class CommandResult:
    time_ns: int
    uid: str
    status: str
    reason: str


@dataclass(frozen=True)
class NodeObservation:
    time_ns: int
    event: str
    ecu: str
    dominant: bool
    duration_ns: int
    tec: int
    rec: int
    state: str
    can_id: int
    payload: bytes
    frame_uid: str
    attempt: int
    reason: str


@dataclass(frozen=True)
class NodeWindowResult:
    target_ns: int
    node_name: str
    bit_ns: int
    deliveries: list[Delivery]
    commands: list[CommandResult]
    observations: list[NodeObservation]
    dropped_observations: int


def node_window_request(now_ns, target_ns, frames, commands):
    request = window_request(now_ns, target_ns, frames).replace("STEP2 ", "STEP3 ", 1)
    if len(commands) > MAX_NODE_COMMANDS or len({c.uid for c in commands}) != len(commands):
        raise ValueError("duplicate or excessive node commands")
    lines = []
    for command in commands:
        line = command.line()
        if not now_ns <= command.time_ns <= target_ns:
            raise ValueError("node command is outside the simulation window")
        lines.append(line)
    if lines:
        request += "\n" + "\n".join(lines)
    if len(request.encode()) > MAX_REQUEST_BYTES:
        raise ValueError("window request exceeds transport limit")
    return request


def node_window_response(response, now_ns, target_ns, expected_commands=()):
    lines = response.splitlines()
    if lines and lines[0].startswith("ERR3 "):
        raise ValueError(f"native node request rejected: {lines[0]}")
    if not lines or lines[0] != f"OK3 {target_ns}":
        raise ValueError("response does not match the requested external-node boundary")
    deliveries, results, observations = [], [], []
    node_name, bit_ns, dropped = None, None, None
    for line in lines[1:]:
        fields = line.split()
        if fields and fields[0] == "RX":
            deliveries.append(line)
        elif len(fields) == 3 and fields[0] == "NODE" and node_name is None:
            node_name, bit_ns = fields[1], int(fields[2])
            if not valid_token(node_name) or bit_ns < 2:
                raise ValueError("invalid node metadata")
        elif len(fields) == 2 and fields[0] == "DROPPED" and dropped is None:
            dropped = int(fields[1])
            if dropped < 0:
                raise ValueError("invalid dropped observation count")
        elif len(fields) == 5 and fields[0] == "CMD":
            result = CommandResult(int(fields[1]), *fields[2:])
            if not (
                now_ns <= result.time_ns <= target_ns
                and valid_token(result.uid)
                and result.status in ("submitted", "rejected")
                and valid_token(result.reason)
            ):
                raise ValueError("invalid node command result")
            results.append(result)
        elif len(fields) == 14 and fields[0] == "OBS":
            (
                _,
                timestamp,
                event,
                ecu,
                dominant,
                duration,
                tec,
                rec,
                state,
                can_id,
                payload,
                uid,
                attempt,
                reason,
            ) = fields
            observation = NodeObservation(
                int(timestamp),
                event,
                ecu,
                dominant == "1",
                int(duration),
                int(tec),
                int(rec),
                state,
                int(can_id),
                b"" if payload == "-" else bytes.fromhex(payload),
                uid,
                int(attempt),
                reason,
            )
            wire = event.startswith("wire_")
            if not (
                now_ns <= observation.time_ns <= target_ns
                and dominant in ("0", "1")
                and observation.duration_ns >= 0
                and len(observation.payload) <= 8
                and observation.attempt >= 0
                and all(valid_token(v) for v in (event, ecu, state, uid, reason))
                and (
                    (wire and observation.tec == observation.rec == observation.can_id == -1)
                    or (
                        not wire
                        and 0 <= observation.tec <= 256
                        and 0 <= observation.rec <= 255
                        and 0 <= observation.can_id <= 0x7FF
                    )
                )
            ):
                raise ValueError("invalid node observation")
            observations.append(observation)
        else:
            raise ValueError("unknown external-node response record")
    if (
        node_name is None
        or dropped is None
        or len(results) > MAX_NODE_COMMANDS
        or len(observations) > 65536
    ):
        raise ValueError("incomplete or excessive external-node response")
    expected = {command.uid: command.time_ns for command in expected_commands}
    actual = {result.uid: result.time_ns for result in results}
    if len(actual) != len(results) or actual != expected:
        raise ValueError("missing, duplicate or unexpected command results")
    for records in (results, observations):
        if any(a.time_ns > b.time_ns for a, b in zip(records, records[1:])):
            raise ValueError("node records are not in simulation-time order")
    decoded = window_response("\n".join([f"OK2 {target_ns}", *deliveries]), now_ns, target_ns)
    return NodeWindowResult(target_ns, node_name, bit_ns, decoded, results, observations, dropped)
