"""夹爪/灯光 UDP2CAN 上报通道单元测试。"""
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication.control_udp import (
    EXTENDED_FRAME,
    STANDARD_FRAME,
    ControlUdpDevice,
    decode_frames,
    encode_frame,
)
from communication.hardware_runtime import HardwareRecognitionRuntime
from config.config import MODE_CONFIG
from gripper.gripper import Gripper

BASE_CONFIG = {
    "enabled": True,
    "host": "127.0.0.1",
    "port": 9000,
    "local_port": 0,
    "send_period_s": 0.0,
    "receive_timeout_s": 0.1,
    "frame_info": STANDARD_FRAME,
    "control_id": 0x2A4,
    "feedback_id": 0x3B7,
    "gripper_codes": {"none": 0, "open": 1, "close": 2, "stop": 3},
    "light_codes": {"off": 0, "on": 1},
}


class FakeSocket:
    def __init__(self):
        self.sent = []
        self.closed = False
        self.bound = None
        self.timeout = None

    def bind(self, address):
        self.bound = address

    def settimeout(self, value):
        self.timeout = value

    def sendto(self, data, address):
        self.sent.append((bytes(data), address))

    def close(self):
        self.closed = True


def frames(sock):
    return [data for data, _ in sock.sent]


class ControlUdpDeviceTests(unittest.TestCase):
    def test_commands_are_encoded_as_udp2can_frames(self):
        sock = FakeSocket()
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=lambda: sock)
        self.assertTrue(device.connect())
        self.assertEqual(len(sock.sent), 1)  # 连接后先上报一次初始状态

        idle = frames(sock)[0]
        self.assertEqual(len(idle), 13)
        self.assertEqual(idle[0], 0x08)                       # 标准帧
        self.assertEqual(int.from_bytes(idle[1:5], "big"), 0x2A4)
        self.assertEqual(idle[5:], bytes(8))                  # gripper=0 light=0
        self.assertEqual(sock.sent[0][1], ("127.0.0.1", 9000))

        device.set_gripper("open")
        self.assertEqual(frames(sock)[-1][5], 1)
        device.set_light(True)
        self.assertEqual(frames(sock)[-1][5:7], bytes([1, 1]))

        device.set_gripper("close")
        self.assertEqual(frames(sock)[-1][5], 2)

        device.disconnect()
        self.assertEqual(frames(sock)[-1][5], 3)  # 断开时补发停止
        self.assertEqual(frames(sock)[-1][6], 1)  # 灯光状态保持不变
        self.assertTrue(sock.closed)
        self.assertFalse(device.connected)

    def test_invalid_config_is_rejected(self):
        for override in (
            {"port": 0},
            {"host": ""},
            {"local_port": 70000},
            {"send_period_s": -1},
            {"frame_info": 0x0C},
            {"control_id": 0x800},      # 标准帧最多 11 位
            {"feedback_id": -1},
        ):
            with self.assertRaises(ValueError):
                ControlUdpDevice(dict(BASE_CONFIG, **override))

    def test_extended_frame_accepts_29_bit_ids(self):
        config = dict(BASE_CONFIG, frame_info=EXTENDED_FRAME, control_id=0x18FF50E5)
        device = ControlUdpDevice(config, socket_factory=FakeSocket)
        self.assertEqual(device.current_frame()[0], 0x88)
        self.assertEqual(int.from_bytes(device.current_frame()[1:5], "big"), 0x18FF50E5)

    def test_unknown_gripper_command_raises(self):
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=FakeSocket)
        device.connect()
        with self.assertRaises(ValueError):
            device.set_gripper("spin")
        device.disconnect()

    def test_wait_for_gripper_state_uses_fresh_feedback(self):
        sock = FakeSocket()
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=lambda: sock)
        device.connect()
        started = time.monotonic()
        self.assertFalse(device.wait_for_gripper_state((4,), timeout_s=0.02, since=started))
        device._last_feedback = {"gripper": 4, "gripper_state": "open_reached"}
        device._feedback_at = started - 1.0  # 旧反馈，不能算本次到位
        self.assertFalse(device.wait_for_gripper_state((4,), timeout_s=0.02, since=started))
        device._feedback_at = time.monotonic()  # 新反馈
        self.assertTrue(device.wait_for_gripper_state((4,), timeout_s=0.02, since=started))
        device.disconnect()

    def test_feedback_frame_is_decoded(self):
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=FakeSocket)
        # 0x3B7 反馈：gripper=2（闭合中） light=1
        datagram = encode_frame(STANDARD_FRAME, 0x3B7, bytes([2, 1, 0, 0, 0, 0, 0, 0]))
        feedback = device.decode_datagram(datagram)
        self.assertEqual(feedback["can_id"], 0x3B7)
        self.assertEqual(feedback["gripper"], 2)
        self.assertEqual(feedback["gripper_state"], "closing")
        self.assertEqual(feedback["light"], 1)

        # V3 到位反馈：0x4 张开到位 / 0x5 闭合到位
        for code, state in ((4, "open_reached"), (5, "close_reached")):
            datagram = encode_frame(STANDARD_FRAME, 0x3B7, bytes([code, 0, 0, 0, 0, 0, 0, 0]))
            feedback = device.decode_datagram(datagram)
            self.assertEqual(feedback["gripper"], code)
            self.assertEqual(feedback["gripper_state"], state)

    def test_feedback_sticky_datagrams_are_split(self):
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=FakeSocket)
        other = encode_frame(STANDARD_FRAME, 0x123, bytes([9] * 8))
        feedback = encode_frame(STANDARD_FRAME, 0x3B7, bytes([3, 0, 0, 0, 0, 0, 0, 0]))
        parsed = decode_frames(other + feedback)
        self.assertEqual(len(parsed), 2)
        self.assertEqual(device.decode_datagram(other + feedback)["gripper"], 3)

    def test_incomplete_tail_is_ignored(self):
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=FakeSocket)
        partial = encode_frame(STANDARD_FRAME, 0x3B7, bytes([2, 0, 0, 0, 0, 0, 0, 0])) + b"\x08\x00"
        frames_parsed = decode_frames(partial)
        self.assertEqual(len(frames_parsed), 1)
        self.assertEqual(device.decode_datagram(partial)["gripper"], 2)


class FakeControlDevice:
    def __init__(self, reached=True, initial_feedback=0):
        self.calls = []
        self.lights = []
        self.connected = False
        self.reached = reached
        self.wait_calls = []
        self.feedback_code = initial_feedback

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

    def wait_for_gripper_state(self, target_codes, timeout_s=5.0, since=None):
        self.wait_calls.append((tuple(target_codes), timeout_s, since))
        if self.reached:
            self.feedback_code = int(target_codes[0])
        return self.reached

    def get_feedback(self):
        states = {4: "open_reached", 5: "close_reached"}
        return {
            "gripper": self.feedback_code,
            "gripper_state": states.get(self.feedback_code, "unknown"),
            "light": 0,
        }


class GripperTests(unittest.TestCase):
    def test_open_close_wait_for_in_place_feedback(self):
        device = FakeControlDevice(reached=True)
        gripper = Gripper(device)
        gripper.config["feedback_timeout_s"] = 2.0
        self.assertTrue(gripper.connect())
        self.assertTrue(gripper.open())
        self.assertTrue(gripper.close())
        self.assertEqual(device.calls, ["open", "close"])
        self.assertEqual([item[0] for item in device.wait_calls], [(4,), (5,)])
        self.assertEqual([item[1] for item in device.wait_calls], [2.0, 2.0])
        self.assertEqual(gripper.get_feedback()["gripper_state"], "close_reached")

    def test_timeout_sends_stop_and_returns_false(self):
        device = FakeControlDevice(reached=False)
        gripper = Gripper(device)
        gripper.config["feedback_timeout_s"] = 0.01
        self.assertFalse(gripper.open())
        self.assertEqual(device.calls, ["open", "stop"])

    def test_already_in_place_does_not_wait_for_new_feedback(self):
        device = FakeControlDevice(reached=True, initial_feedback=4)
        gripper = Gripper(device)
        self.assertTrue(gripper.open())
        self.assertEqual(device.calls, ["open"])
        self.assertEqual(device.wait_calls, [])

    def test_missing_device_fails_closed(self):
        gripper = Gripper()
        self.assertFalse(gripper.available)
        self.assertFalse(gripper.connect())


class RuntimeControlUdpTests(unittest.TestCase):
    def test_gripper_and_light_share_one_device(self):
        device = FakeControlDevice()
        runtime = HardwareRecognitionRuntime(control_udp=device, mode_config=MODE_CONFIG)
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
