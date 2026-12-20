"""0x204 / 0x3B7 手动控制 CAN 接口与夹爪指令测试。"""
from collections import deque
from pathlib import Path
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
DEPS = ROOT / ".pydeps_cam"
if DEPS.is_dir():  # python-can / zlgcan 随项目一起分发
    sys.path.insert(0, str(DEPS))

from communication.control_can import ControlCanDevice
from communication.hardware_runtime import HardwareRecognitionRuntime
from config.config import MODE_CONFIG
from gripper.gripper import Gripper


class FakeMessage:
    def __init__(self, arbitration_id, data):
        self.arbitration_id = arbitration_id
        self.data = bytearray(data)


class FakeBus:
    def __init__(self):
        self.sent = []
        self.rx = deque()
        self.shutdown_called = False

    def send(self, message, timeout=None):
        self.sent.append((message.arbitration_id, bytes(message.data)))

    def recv(self, timeout=None):
        return self.rx.popleft() if self.rx else None

    def shutdown(self):
        self.shutdown_called = True


def device_config(**overrides):
    config = {
        "enabled": True,
        "interface": "virtual",
        "channel": "vcan0",
        "bitrate": 500_000,
        "fd": False,
        "data_bitrate": 5_000_000,
        "control_id": 0x204,
        "feedback_id": 0x3B7,
        "command_period_s": 0.02,
        "receive_timeout_s": 0.01,
        "send_timeout_s": 0.1,
        "gripper_codes": {"none": 0x0, "open": 0x1, "close": 0x2, "stop": 0x3},
        "light_codes": {"off": 0x0, "on": 0x1},
    }
    config.update(overrides)
    return config


def wait_for(bus, predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for arbitration_id, data in list(bus.sent):
            if predicate(arbitration_id, data):
                return data
        time.sleep(0.005)
    return None


class ControlCanDeviceTests(unittest.TestCase):
    def test_cyclic_frame_carries_gripper_and_light(self):
        bus = FakeBus()
        device = ControlCanDevice(device_config(), bus_factory=lambda config: bus)
        self.assertTrue(device.connect())

        idle = wait_for(bus, lambda aid, data: aid == 0x204 and data[:2] == b"\x00\x00")
        self.assertIsNotNone(idle)
        self.assertEqual(len(idle), 8)

        device.set_gripper("open")
        self.assertIsNotNone(wait_for(bus, lambda aid, data: aid == 0x204 and data[0] == 0x1))

        device.set_light(True)
        self.assertIsNotNone(wait_for(bus, lambda aid, data: aid == 0x204 and data[:2] == b"\x01\x01"))

        device.set_gripper("stop")
        device.set_light(False)
        self.assertIsNotNone(wait_for(bus, lambda aid, data: aid == 0x204 and data[:2] == b"\x03\x00"))

        device.disconnect()
        self.assertTrue(bus.shutdown_called)

    def test_feedback_frame_is_parsed(self):
        bus = FakeBus()
        device = ControlCanDevice(device_config(), bus_factory=lambda config: bus)
        self.assertTrue(device.connect())
        bus.rx.append(FakeMessage(0x3B7, bytes([0x02, 0x01, 0, 0, 0, 0, 0, 0])))

        deadline = time.monotonic() + 1.0
        feedback = None
        while time.monotonic() < deadline and feedback is None:
            feedback = device.get_feedback()
            time.sleep(0.01)
        self.assertIsNotNone(feedback)
        self.assertEqual(feedback["gripper"], 0x02)
        self.assertEqual(feedback["light"], 0x01)
        device.disconnect()

    def test_unknown_gripper_command_is_rejected(self):
        device = ControlCanDevice(device_config(), bus_factory=lambda config: FakeBus())
        device.connect()
        with self.assertRaises(ValueError):
            device.set_gripper("squeeze")
        device.disconnect()


class FakeControlDevice:
    def __init__(self):
        self.calls = []
        self.lights = []
        self.connected = False

    def connect(self):
        self.connected = True
        return True

    def disconnect(self):
        self.connected = False

    def set_gripper(self, command):
        self.calls.append(command)
        return True

    def set_light(self, on):
        self.lights.append(on)
        return True

    def get_feedback(self):
        return {"gripper": 0x3, "light": 0x0}


class GripperTests(unittest.TestCase):
    def test_open_close_send_codes_then_stop(self):
        device = FakeControlDevice()
        gripper = Gripper(device)
        gripper.config.update(open_duration_s=0.01, close_duration_s=0.01)
        self.assertTrue(gripper.connect())
        self.assertTrue(gripper.open())
        self.assertTrue(gripper.close())
        self.assertEqual(device.calls, ["open", "stop", "close", "stop"])
        self.assertEqual(gripper.get_feedback()["gripper"], 0x3)

    def test_missing_device_fails_closed(self):
        gripper = Gripper()
        self.assertFalse(gripper.available)
        self.assertFalse(gripper.connect())


class RuntimeControlCanTests(unittest.TestCase):
    def test_gripper_and_light_share_one_device(self):
        device = FakeControlDevice()
        runtime = HardwareRecognitionRuntime(control_can=device, mode_config=MODE_CONFIG)
        self.assertTrue(runtime._ensure_gripper())
        self.assertIs(runtime._gripper.device, device)
        self.assertTrue(runtime._ensure_light())
        self.assertIs(runtime._light_device, device)

        response = runtime.light_control({"on": True})
        self.assertTrue(response["accepted"])
        self.assertEqual(device.lights, [True])
        self.assertTrue(runtime.light_state["on"])


if __name__ == "__main__":
    unittest.main()
