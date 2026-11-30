import json

from attack_controller import AttackController


class SmokeController(AttackController):
    def __init__(self):
        super().__init__()
        self.uid = self.send_frame(time_ns=1_000_000, can_id=0x123, payload=b"\x55")

    def on_result(self, result):
        for command in result.commands:
            print(json.dumps({"type": "node_command", "uid": command.uid,
                              "status": command.status, "reason": command.reason}), flush=True)
        for observation in result.observations:
            if observation.frame_uid == self.uid:
                print(json.dumps({"type": "node_observation", "event": observation.event,
                                  "ecu": observation.ecu, "time_ns": observation.time_ns}), flush=True)
