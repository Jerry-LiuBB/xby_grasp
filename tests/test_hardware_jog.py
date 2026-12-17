"""Hardware-runtime jog/sample-can integration with a fake robot."""
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication.hardware_runtime import HardwareRecognitionRuntime
from config.config import MODE_CONFIG


class FakeRobot:
    def __init__(self):
        self.joints = [0.0] * 6
        self.moves = []
        self.stops = 0

    def get_current_joint(self):
        return list(self.joints)

    def movej(self, target, v=None, r=None, block=None):
        self.moves.append((list(target), v))
        self.joints = [float(value) for value in target]
        return True

    def movej_fd(self, target, follow=False, expand=0, trajectory_mode=0, radio=0):
        return self.movej(target)

    def stop_motion(self):
        self.stops += 1
        return True


class FakeSampleCan:
    def __init__(self):
        self.busy = False
        self.actions = []
        self.stopped = False

    def execute(self, action):
        self.actions.append(action)
        return True

    def stop(self):
        self.stopped = True

    def disconnect(self):
        return None


def runtime_with_fake_robot():
    robot = FakeRobot()
    runtime = HardwareRecognitionRuntime(robot=robot, mode_config=MODE_CONFIG)
    runtime._robot_connected = True
    runtime.system_state = "idle"
    runtime.operation_mode = "manual"
    return runtime, robot


class HardwareJogTests(unittest.TestCase):
    def test_jog_moves_and_hold_stops(self):
        runtime, robot = runtime_with_fake_robot()
        response = runtime.manual_jog(
            ["increase", "hold", "hold", "hold", "hold", "decrease"],
            speed=10,
        )
        self.assertTrue(response["accepted"])
        self.assertEqual(response["mode"], "manual")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not robot.moves:
            time.sleep(0.02)
        self.assertTrue(robot.moves)
        self.assertGreater(robot.moves[0][0][0], 0)
        self.assertLess(robot.moves[0][0][5], 0)
        self.assertFalse(runtime.set_mode("auto")["accepted"])

        stop = runtime.manual_jog(["hold"] * 6, speed=10)
        self.assertTrue(stop["accepted"])
        self.assertEqual(runtime.system_state, "idle")
        deadline = time.monotonic() + 1.0
        moves_at_stop = len(robot.moves)
        while time.monotonic() < deadline:
            time.sleep(0.05)
            if len(robot.moves) == moves_at_stop:
                break
        self.assertEqual(len(robot.moves), moves_at_stop)
        runtime.shutdown()

    def test_jog_requires_manual_mode(self):
        runtime, robot = runtime_with_fake_robot()
        runtime.operation_mode = "auto"
        response = runtime.manual_jog(["increase"] * 6, speed=10)
        self.assertEqual(response["code"], "mode_mismatch")
        self.assertEqual(robot.moves, [])

    def test_sample_can_returns_completed(self):
        runtime, _ = runtime_with_fake_robot()
        actuator = FakeSampleCan()
        runtime._sample_can = actuator
        runtime._sample_can_connected = True
        response = runtime.sample_can("motor2_extend", timeout_ms=15000)
        self.assertTrue(response["accepted"])
        self.assertEqual(response["robot_result"], "completed")
        self.assertEqual(response["action"], "motor2_extend")
        self.assertEqual(actuator.actions, ["motor2_extend"])
        runtime.system_state = "emergency_stop"
        self.assertEqual(runtime.sample_can("none")["code"], "emergency_stop")


if __name__ == "__main__":
    unittest.main()
