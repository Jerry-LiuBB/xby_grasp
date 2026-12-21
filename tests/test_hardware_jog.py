"""Hardware-runtime jog/sample-can integration with a fake robot."""
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import communication.hardware_runtime as hardware_runtime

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


class BlockingRobot(FakeRobot):
    """movej 阻塞到 stop_motion 或超时，用于验证两条链路的相互接管。"""

    def __init__(self):
        super().__init__()
        self.release = threading.Event()
        self.stop_calls = 0

    def movej(self, target, v=None, r=None, block=None):
        self.moves.append((list(target), v))
        self.release.wait(3.0)
        self.joints = [float(value) for value in target]
        return True

    def stop_motion(self):
        self.stops += 1
        self.stop_calls += 1
        self.release.set()
        return True


def runtime_with_fake_robot():
    robot = FakeRobot()
    runtime = HardwareRecognitionRuntime(robot=robot, mode_config=MODE_CONFIG)
    runtime._robot_connected = True
    runtime.system_state = "idle"
    runtime.operation_mode = "manual"
    return runtime, robot


class ManualJointMoveTests(unittest.TestCase):
    def test_absolute_move_is_async_and_reports_completion(self):
        runtime, robot = runtime_with_fake_robot()
        response = runtime.manual_joint_move([10, -20, 30, 0, 50, 0], speed=10)
        self.assertTrue(response["accepted"])
        self.assertEqual(response["robot_result"], "accepted")

        result = runtime.wait_manual_motion(timeout_s=2.0)
        self.assertTrue(result["success"])
        self.assertEqual(robot.joints[0], 10)
        self.assertEqual(runtime.system_state, "idle")

    def test_absolute_move_stops_active_jog(self):
        runtime, robot = runtime_with_fake_robot()
        self.assertTrue(runtime.manual_jog(
            ["increase", "hold", "hold", "hold", "hold", "hold"], speed=10
        )["accepted"])
        response = runtime.manual_joint_move([5, 0, 0, 0, 0, 0], speed=10)
        self.assertTrue(response["accepted"])
        self.assertFalse(runtime._jog.running)
        self.assertTrue(runtime.wait_manual_motion(timeout_s=2.0)["success"])
        self.assertEqual(robot.joints[0], 5)

    def test_absolute_move_reads_target_file(self):
        runtime, robot = runtime_with_fake_robot()
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "manual_joint_targets.json")
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(
                    {"target_joints_deg": [7, 8, 9, 10, 11, 12], "speed_percent": 5},
                    handle,
                )
            with mock.patch.dict(
                hardware_runtime.MANUAL_JOINT_CONFIG,
                {"target_file": path, "section": None},
            ):
                response = runtime.manual_joint_move(None)
                self.assertTrue(response["accepted"])
                self.assertEqual(response["target_source"], "file")
                self.assertEqual(response["speed_percent"], 5)
                self.assertTrue(runtime.wait_manual_motion(timeout_s=2.0)["success"])
        self.assertEqual(robot.joints, [7, 8, 9, 10, 11, 12])

    def test_missing_target_file_reports_error(self):
        runtime, _ = runtime_with_fake_robot()
        missing = os.path.join(tempfile.gettempdir(), "no_such_joint_targets.json")
        with mock.patch.dict(
            hardware_runtime.MANUAL_JOINT_CONFIG,
            {"target_file": missing, "section": None},
        ):
            response = runtime.manual_joint_move(None)
        self.assertFalse(response["accepted"])
        self.assertEqual(response["code"], "target_file_missing")

    def test_jog_preempts_absolute_move(self):
        robot = BlockingRobot()
        runtime = HardwareRecognitionRuntime(robot=robot, mode_config=MODE_CONFIG)
        runtime._robot_connected = True
        runtime.system_state = "idle"
        runtime.operation_mode = "manual"

        self.assertTrue(runtime.manual_joint_move([10, 0, 0, 0, 0, 0], speed=10)["accepted"])
        self.assertTrue(runtime._manual_move_active())

        jog = runtime.manual_jog(["increase", "hold", "hold", "hold", "hold", "hold"], speed=10)
        self.assertTrue(jog["accepted"])
        self.assertGreaterEqual(robot.stop_calls, 1)
        self.assertEqual(runtime.system_state, "manual_jogging")

        runtime.manual_jog(["hold"] * 6)
        self.assertEqual(runtime.system_state, "idle")
        runtime.shutdown()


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


class SlowJogRobot(FakeRobot):
    """movej_fd 慢调用，验证 hold 不再阻塞调用线程。"""

    def __init__(self, delay=0.3):
        super().__init__()
        self.delay = delay

    def movej_fd(self, target, follow=False, expand=0, trajectory_mode=0, radio=0):
        self.moves.append((list(target), None))
        time.sleep(self.delay)
        self.joints = [float(value) for value in target]
        return True


class JogWatchdogTests(unittest.TestCase):
    def test_watchdog_stops_when_commands_stop(self):
        from communication.jog_controller import ManualJogController

        stopped = []
        config = dict(MODE_CONFIG, manual_jog_timeout_s=0.3)
        controller = ManualJogController(FakeRobot(), config, on_stop=stopped.append)
        controller.update(["increase", "hold", "hold", "hold", "hold", "hold"], 10)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and controller.running:
            time.sleep(0.02)
        self.assertFalse(controller.running)
        self.assertEqual(controller.last_stop_reason, "jog_timeout")
        self.assertEqual(stopped, ["jog_timeout"])

    def test_hold_does_not_block_the_caller(self):
        from communication.jog_controller import ManualJogController

        robot = SlowJogRobot(delay=0.4)
        controller = ManualJogController(robot, dict(MODE_CONFIG, manual_jog_timeout_s=5.0))
        controller.update(["increase", "hold", "hold", "hold", "hold", "hold"], 10)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not robot.moves:
            time.sleep(0.01)
        self.assertTrue(robot.moves)
        started = time.monotonic()
        controller.update(["hold"] * 6, 10)
        self.assertLess(time.monotonic() - started, 0.2)
        controller.stop(wait_s=1.0)

    def test_timeout_resets_runtime_state(self):
        robot = FakeRobot()
        runtime = HardwareRecognitionRuntime(
            robot=robot, mode_config=dict(MODE_CONFIG, manual_jog_timeout_s=0.3)
        )
        runtime._robot_connected = True
        runtime.system_state = "idle"
        runtime.operation_mode = "manual"
        response = runtime.manual_jog(
            ["increase", "hold", "hold", "hold", "hold", "hold"], speed=10
        )
        self.assertTrue(response["accepted"])
        time.sleep(0.9)
        self.assertFalse(runtime._jog.running)
        self.assertEqual(runtime.system_state, "idle")
        runtime.shutdown()

    def test_duplicate_jog_is_reported_without_restarting(self):
        runtime, _ = runtime_with_fake_robot()
        first = runtime.manual_jog(["increase", "hold", "hold", "hold", "hold", "hold"], speed=10)
        second = runtime.manual_jog(["increase", "hold", "hold", "hold", "hold", "hold"], speed=10)
        self.assertFalse(first.get("duplicate"))
        self.assertTrue(second.get("duplicate"))
        hold = runtime.manual_jog(["hold"] * 6, speed=10)
        hold_again = runtime.manual_jog(["hold"] * 6, speed=10)
        self.assertFalse(hold.get("duplicate"))
        self.assertTrue(hold_again.get("duplicate"))
        runtime.shutdown()


if __name__ == "__main__":
    unittest.main()
