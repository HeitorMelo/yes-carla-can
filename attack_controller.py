"""Python extension interface for the optional OMNeT++ controlled CAN node.

No attack strategy is implemented. Subclass plan_window/on_result, or submit
commands from another Python component. The coordinator owns transport/time.
"""

from __future__ import annotations

import heapq
import importlib
import threading

from can_cosim import MAX_NODE_COMMANDS, NodeCommand, NodeWindowResult


class AttackController:
    def __init__(self):
        self.last_result: NodeWindowResult | None = None
        self._pending = []
        self._pending_uids = set()
        self._committed_until = 0
        self._sequence = 0
        self._lock = threading.Lock()

    def submit(self, command: NodeCommand):
        command.line()  # Validate before accepting it into the bounded queue.
        with self._lock:
            if len(self._pending) >= 4096:
                raise ValueError("external command queue is full")
            if command.uid in self._pending_uids:
                raise ValueError("duplicate pending command UID")
            if command.time_ns < self._committed_until:
                raise ValueError("command deadline is already committed")
            self._sequence += 1
            heapq.heappush(self._pending, (command.time_ns, self._sequence, command))
            self._pending_uids.add(command.uid)
        return command.uid

    def _schedule(self, time_ns, action, **fields):
        with self._lock:
            self._sequence += 1
            uid = f"external:{self._sequence}"
        return self.submit(NodeCommand(time_ns, uid, action, **fields))

    def send_frame(self, time_ns, can_id, payload):
        return self._schedule(time_ns, "SEND", can_id=can_id, payload=bytes(payload))

    def drive_bits(self, time_ns, dominant, duration_bits):
        return self._schedule(time_ns, "DRIVE", dominant=dominant, duration_bits=duration_bits)

    def override_local_sample(self, time_ns, ecu, dominant):
        """Explicit observation instrumentation, not an electrical bus action."""
        return self._schedule(time_ns, "LOCAL_SAMPLE", target=ecu, dominant=dominant)

    def reset_controller(self, time_ns):
        """Request reinitialization of this node, subject to its manual-reset policy."""
        return self._schedule(time_ns, "RESET")

    def plan_window(self, now_ns, target_ns):
        """Return timed inputs for this window; the default only drains submitted work."""
        if not (
            isinstance(now_ns, int)
            and isinstance(target_ns, int)
            and 0 <= now_ns < target_ns <= 2**63 - 1
        ):
            raise ValueError("invalid simulation window")
        with self._lock:
            if now_ns < self._committed_until:
                raise ValueError("simulation window overlaps committed work")
            due = [item for item in self._pending if item[0] <= target_ns]
            if any(item[0] < now_ns for item in due):
                raise ValueError("queued command missed its simulation deadline")
            if len(due) > MAX_NODE_COMMANDS:
                raise ValueError("too many commands in one window; reduce the window duration")
            commands = [heapq.heappop(self._pending)[2] for _ in due]
            self._pending_uids.difference_update(command.uid for command in commands)
            self._committed_until = target_ns
            return commands

    def receive_result(self, result: NodeWindowResult):
        with self._lock:
            self.last_result = result
            self._committed_until = max(self._committed_until, result.target_ns)
        self.on_result(result)

    def on_result(self, result: NodeWindowResult):
        """Extension hook for observations/results from the completed window."""


def load_controller(reference):
    module_name, separator, class_name = reference.partition(":")
    if not separator or not module_name or not class_name:
        raise ValueError("controller must be specified as module:Class")
    controller = getattr(importlib.import_module(module_name), class_name)()
    if not isinstance(controller, AttackController):
        raise TypeError("controller must inherit from AttackController")
    return controller
