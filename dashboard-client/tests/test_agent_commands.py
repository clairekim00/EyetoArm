import unittest

from eyetoarm.gui.agent_commands import COMMANDS, build_request


class AgentCommandTests(unittest.TestCase):
    def test_builds_all_nine_contract_commands(self):
        cases = [
            ("START", {}), ("PAUSE", {}), ("RESUME", {}), ("STOP", {}),
            ("SET_AUTO_RECOVERY", {"flag": False}),
            ("RETRY", {"task_id": "T3"}), ("CANCEL", {"task_id": "T3"}),
            ("SET_MAX_COUNT", {"part_class": "BOLT_A", "max_count": 10}),
            ("EMPTY_BIN", {"part_class": "NUT"}),
        ]
        self.assertEqual({name for name, _ in cases}, COMMANDS)
        for command, fields in cases:
            with self.subTest(command=command):
                request = build_request(command, **fields)
                self.assertEqual(request["command"], command)
                self.assertTrue(request["request_id"])
                self.assertEqual(request["requester"], "GUI")
                self.assertEqual({k: v for k, v in request.items()
                                  if k not in {"command", "request_id", "requester"}}, fields)

    def test_rejects_invalid_or_unsupported_fields(self):
        invalid = [
            ("UNKNOWN", {}), ("START", {"flag": True}),
            ("SET_AUTO_RECOVERY", {"flag": 1}), ("RETRY", {"task_id": ""}),
            ("SET_MAX_COUNT", {"part_class": "BOLT_A", "max_count": True}),
            ("SET_MAX_COUNT", {"part_class": "BOLT_A", "max_count": 0}),
            ("SET_MAX_COUNT", {"part_class": "BOLT_A", "max_count": 1 << 32}),
            ("EMPTY_BIN", {"part_class": "BOLT_A"}),
        ]
        for command, fields in invalid:
            with self.subTest(command=command, fields=fields), self.assertRaises(ValueError):
                build_request(command, **fields)


if __name__ == "__main__":
    unittest.main()
