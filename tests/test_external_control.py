"""Contracts for the optional controlled node, without network or vehicle dependencies."""

import pytest

from attack_controller import AttackController, load_controller
from can_cosim import NodeCommand, node_step_request, node_step_response


@pytest.mark.parametrize(
    "command,line",
    [
        (NodeCommand(5, "one", "SEND", can_id=291, payload=b"\x55"), "NODE 5 one SEND 291 55"),
        (NodeCommand(5, "one", "SEND"), "NODE 5 one SEND 0 -"),
        (NodeCommand(5, "one", "DRIVE", dominant=False, duration_bits=2), "NODE 5 one DRIVE 0 2"),
        (
            NodeCommand(5, "one", "LOCAL_SAMPLE", target="Body_ECU", dominant=True),
            "NODE 5 one LOCAL_SAMPLE Body_ECU 1",
        ),
        (NodeCommand(5, "one", "RESET"), "NODE 5 one RESET"),
    ],
)
def test_command_encoding(command, line):
    assert command.line() == line
    assert node_step_request(0, 10, [], [command]) == "STEP3 10\n" + line


@pytest.mark.parametrize(
    "fields",
    [
        {"time_ns": -1},
        {"uid": "bad name"},
        {"action": "EXEC"},
        {"can_id": 2048},
        {"payload": b"123456789"},
        {"action": "DRIVE", "dominant": 1, "duration_bits": 2},
        {"action": "DRIVE", "duration_bits": 0},
        {"action": "DRIVE", "duration_bits": 65537},
        {"action": "LOCAL_SAMPLE", "target": ""},
    ],
)
def test_invalid_command(fields):
    arguments = dict(time_ns=5, uid="one", action="SEND") | fields
    with pytest.raises(ValueError):
        NodeCommand(**arguments).line()


def test_request_limits():
    command = NodeCommand(5, "one", "RESET")
    for commands in (
        [command, command],
        [NodeCommand(5, str(i), "RESET") for i in range(129)],
        [NodeCommand(11, "late", "RESET")],
    ):
        with pytest.raises(ValueError):
            node_step_request(0, 10, [], commands)


def test_queue_deadlines_order_and_duplicates():
    controller = AttackController()
    later = controller.send_frame(20, 291, b"\x55")
    earlier = controller.reset_controller(5)
    with pytest.raises(ValueError, match="duplicate"):
        controller.submit(NodeCommand(5, earlier, "RESET"))
    assert [c.uid for c in controller.plan_window(0, 10)] == [earlier]
    with pytest.raises(ValueError, match="committed"):
        controller.reset_controller(9)
    assert [c.uid for c in controller.plan_window(10, 20)] == [later]
    assert controller.plan_window(20, 30) == []


def test_queue_overfull_window_does_not_consume():
    controller = AttackController()
    for i in range(129):
        controller.reset_controller(i)
    with pytest.raises(ValueError, match="too many"):
        controller.plan_window(0, 200)
    assert len(controller.plan_window(0, 127)) == 128
    assert len(controller.plan_window(127, 200)) == 1


RESPONSE = (
    "OK3 10\nNODE External_ECU 2000\nCMD 5 one submitted -\n"
    "OBS 6 tx_queued External_ECU 0 0 0 0 error_active 291 55 one 0 -\n"
    "OBS 7 wire_sample - 1 2000 -1 -1 - -1 - - 0 -\nDROPPED 0\n"
)


def test_response_and_callback():
    result = node_step_response(RESPONSE, 0, 10, [NodeCommand(5, "one", "RESET")])
    assert result.node_name == "External_ECU" and result.bit_ns == 2000
    assert result.observations[0].payload == b"\x55"
    assert result.observations[1].dominant
    controller = load_controller("attack_controller:AttackController")
    controller.receive_result(result)
    assert controller.last_result is result
    with pytest.raises(ValueError, match="committed"):
        controller.reset_controller(9)


@pytest.mark.parametrize(
    "response",
    [
        "ERR3 0 external_node_disabled\n",
        RESPONSE.replace("OK3 10", "OK3 11"),
        RESPONSE.replace("NODE External_ECU 2000\n", ""),
        RESPONSE.replace("DROPPED 0\n", ""),
        RESPONSE.replace("CMD 5", "CMD 11"),
        RESPONSE.replace("submitted", "success"),
        RESPONSE.replace("OBS 7 wire_sample - 1", "OBS 7 wire_sample - 2"),
        RESPONSE.replace("DROPPED 0", "DROPPED -1"),
        RESPONSE + "UNKNOWN\n",
    ],
)
def test_reject_invalid_response(response):
    with pytest.raises(ValueError):
        node_step_response(response, 0, 10, [NodeCommand(5, "one", "RESET")])


def test_plugin_validation():
    with pytest.raises(ValueError):
        load_controller("attack_controller")
    with pytest.raises(TypeError):
        load_controller("builtins:dict")
