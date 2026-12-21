"""夹爪/灯光 UDP2CAN 上报通道单元测试。"""
from pathlib import Path
import sys
import unittest
from unittest import mock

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

    def test_gripper_cycle_sends_open_then_stop(self):
        sock = FakeSocket()
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=lambda: sock)
        device.connect()
        gripper = Gripper(device)
        with mock.patch.dict(gripper.config, {"open_duration_s": 0.0}):
            self.assertTrue(gripper.open())
        self.assertEqual([frame[5] for frame in frames(sock)[-2:]], [1, 3])
        device.disconnect()

    def test_feedback_frame_is_decoded(self):
        device = ControlUdpDevice(dict(BASE_CONFIG), socket_factory=FakeSocket)
        # 0x3B7 反馈：gripper=2 light=1
        datagram = encode_frame(STANDARD_FRAME, 0x3B7, bytes([2, 1, 0, 0, 0, 0, 0, 0]))
        feedback = device.decode_datagram(datagram)
        self.assertEqual(feedback["can_id"], 0x3B7)
        self.assertEqual(feedback["gripper"], 2)
        self.assertEqual(feedback["light"], 1)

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
        return {"gripper": 3, "light": 0}


class GripperTests(unittest.TestCase):
    def test_open_close_send_codes_then_stop(self):
        device = FakeControlDevice()
        gripper = Gripper(device)
        gripper.config.update(open_duration_s=0.01, close_duration_s=0.01)
        self.assertTrue(gripper.connect())
        self.assertTrue(gripper.open())
        self.assertTrue(gripper.close())
        self.assertEqual(device.calls, ["open", "stop", "close", "stop"])
        self.assertEqual(gripper.get_feedback()["gripper"], 3)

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
