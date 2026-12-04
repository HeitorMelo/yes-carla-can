"""Core headless STEP3 tests for Bit-Banger A4 (Brake Failure)."""

from __future__ import annotations

import ctypes
import json
from pathlib import Path
import socket
import subprocess

import cantools

from attack_controller import load_controller
from attacks.a4_error_injection import A4Observer
from can_cosim import ReleaseSchedule, nanoseconds, node_window_request, node_window_response
from can_vehicle_signals import CONTROL_SIGNALS, bounded_value

ROOT = Path(__file__).resolve().parent.parent
DELTA_NS = nanoseconds(0.02)
THROTTLE_ID, BRAKE_ID = 0x600, 0x601


def _zmq_req(endpoint: str, timeout_ms: int = 15000):
    lib = ctypes.CDLL("libzmq.so.5")
    lib.zmq_ctx_new.restype = ctypes.c_void_p
    lib.zmq_socket.argtypes, lib.zmq_socket.restype = [ctypes.c_void_p, ctypes.c_int], ctypes.c_void_p
    lib.zmq_setsockopt.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t]
    lib.zmq_connect.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.zmq_send.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int]
    lib.zmq_msg_init.argtypes = lib.zmq_msg_close.argtypes = [ctypes.c_void_p]
    lib.zmq_msg_recv.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
    lib.zmq_msg_data.argtypes, lib.zmq_msg_data.restype = [ctypes.c_void_p], ctypes.c_void_p
    lib.zmq_msg_size.argtypes, lib.zmq_msg_size.restype = [ctypes.c_void_p], ctypes.c_size_t
    lib.zmq_close.argtypes = lib.zmq_ctx_term.argtypes = [ctypes.c_void_p]

    ctx = lib.zmq_ctx_new()
    sock = lib.zmq_socket(ctx, 3)  # ZMQ_REQ
    for opt, val in ((17, 0), (27, timeout_ms), (28, timeout_ms)):  # LINGER, RCV/SNDTIMEO
        c_val = ctypes.c_int(val)
        assert lib.zmq_setsockopt(sock, opt, ctypes.byref(c_val), ctypes.sizeof(c_val)) == 0
    assert lib.zmq_connect(sock, endpoint.encode()) == 0

    def request(payload: str) -> str:
        data = payload.encode()
        assert lib.zmq_send(sock, data, len(data), 0) == len(data)
        msg = (ctypes.c_ubyte * 64)()
        assert lib.zmq_msg_init(ctypes.byref(msg)) == 0
        try:
            assert lib.zmq_msg_recv(ctypes.byref(msg), sock, 0) >= 0
            return ctypes.string_at(lib.zmq_msg_data(ctypes.byref(msg)), lib.zmq_msg_size(ctypes.byref(msg))).decode()
        finally:
            lib.zmq_msg_close(ctypes.byref(msg))

    def close() -> None:
        lib.zmq_close(sock)
        lib.zmq_ctx_term(ctx)

    return request, close


def _run_a4(ticks: int, *extra_args: str):
    db = cantools.database.load_file(str(ROOT / "data/carla_multi_ecu.dbc"))
    manifest = json.loads((ROOT / "integration/omnet/ecu_manifest.json").read_text())
    schedule = ReleaseSchedule(db.messages, {m["id"]: m["producer"] for m in manifest["messages"]})
    controls = {c.attribute: c.fallback for c in CONTROL_SIGNALS.values()}
    controls.update(throttle=0.7, brake=1.0, steer=0.0)

    def encode(msg):
        vals = {s.name: bounded_value(s, s.initial) for s in msg.signals}
        if msg.name in CONTROL_SIGNALS:
            vals[f"{msg.name}_signal"] = CONTROL_SIGNALS[msg.name].encode(controls)
        return msg.encode(vals)

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        endpoint = f"tcp://127.0.0.1:{s.getsockname()[1]}"

    proc = subprocess.Popen(
        [str(ROOT / "scripts/run_cosim.sh"), "-c", "A4BitBangerBrake", f'--CosimNetwork.bridge.endpoint="{endpoint}"', *extra_args],
        cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    request, close = _zmq_req(endpoint)
    observer = A4Observer(emit_json=False)
    deliveries = []
    try:
        for tick in range(ticks):
            now_ns, target_ns = tick * DELTA_NS, (tick + 1) * DELTA_NS
            frames = schedule.through(target_ns, encode)
            cmds = list(observer.plan_window(now_ns, target_ns))
            result = node_window_response(request(node_window_request(now_ns, target_ns, frames, cmds)), now_ns, target_ns, cmds)
            observer.receive_result(result)
            deliveries.extend(result.deliveries)
        assert request("STOP") == "BYE"
        out, err = proc.communicate(timeout=10)
        assert proc.returncode == 0, f"{out}\n{err}"
    finally:
        close()
        if proc.poll() is None:
            proc.kill()
            proc.communicate(timeout=5)
    return observer, deliveries


def test_a4_observer_contract():
    controller = load_controller("attacks.a4_error_injection:A4Observer")
    assert isinstance(controller, A4Observer)
    assert (controller.target_can_id, controller.victim_ecu) == (BRAKE_ID, "Chassis_ECU")


def test_a4_single_shot_destroys_attempt_and_retries():
    observer, deliveries = _run_a4(110, "--**.external.maxInterventions=1")  # 2.2 s
    assert (observer.bit_errors, observer.bus_off_events, observer.peak_tec) == (1, 0, 8)
    assert observer.victim_state == "error_active" and observer.dropped_observations == 0
    brake_at_2s = [d for d in deliveries if d.can_id == BRAKE_ID and d.released_ns == nanoseconds(2.0)]
    assert len(brake_at_2s) == 1 and brake_at_2s[0].attempt == 3


def test_a4_brake_failure_bus_off():
    observer, deliveries = _run_a4(130)  # 2.6 s (past 2.2 s CARLA 200 ms brake expiry)
    attack_ns = nanoseconds(2.0)
    assert len([d for d in deliveries if d.can_id == BRAKE_ID and d.accepted_ns < attack_ns]) == 20
    assert len([d for d in deliveries if d.can_id == BRAKE_ID and d.accepted_ns >= attack_ns]) == 0
    assert len([d for d in deliveries if d.can_id == THROTTLE_ID and d.accepted_ns >= attack_ns]) == 6
    assert (observer.bit_errors, observer.bus_off_events, observer.peak_tec) == (32, 1, 256)
    assert observer.victim_state == "bus_off" and observer.dropped_observations == 0
    assert observer.bus_off_ns is not None and attack_ns < observer.bus_off_ns < nanoseconds(2.02)
