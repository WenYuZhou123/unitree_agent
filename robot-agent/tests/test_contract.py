import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import unitree_robot_agent as agent  # noqa: E402


class FakeRos:
    def __init__(self):
        self.values = []

    def publish(self, value):
        self.values.append(value)
        return True, "ok"


class ContractTests(unittest.TestCase):
    def test_task_commands_match_host_contract(self):
        ros = FakeRos()
        task = agent.TaskController(ros)
        for operation in (task.startup, lambda: task.begin("blue"), task.home, task.shutdown, task.pause, task.resume):
            self.assertTrue(operation()[0])
        self.assertEqual(ros.values, [1, 2, 3, 4, 5, 6])

    def test_both_routes_publish_command_two(self):
        ros = FakeRos()
        task = agent.TaskController(ros)
        self.assertTrue(task.begin("blue")[0])
        self.assertTrue(task.begin("yellow")[0])
        self.assertEqual(ros.values, [2, 2])

    def test_invalid_route_is_rejected(self):
        self.assertFalse(agent.TaskController(FakeRos()).begin("green")[0])

    def test_a8_frame_has_crc(self):
        frame = agent.SiyiClient().frame(agent.SiyiClient.CMD_CENTER, b"\x01")
        self.assertEqual(frame[:2], b"\x55\x66")
        self.assertEqual(agent.crc16_ccitt(frame[:-2]), int.from_bytes(frame[-2:], "little"))


if __name__ == "__main__":
    unittest.main()
