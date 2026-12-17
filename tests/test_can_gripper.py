"""CAN gripper protocol tests (frame encoding and handshake)."""
from collections import deque
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication.gripper_can import CanSpeedMotor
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
        data = bytes(message.data)
        self.sent.append((message.arbitration_id, data))
        if message.arbitration_id == 0x001 and data == b"\x02\x49\x00":
            self.rx.append(FakeMessage(0x101, b"\x02\x49\x01"))
        elif message.arbitration_id == 0x001 and data == b"\x02\x30\x02":
            self.rx.append(FakeMessage(0x101, b"\x02\x30\x01"))

    def recv(self, timeout=None):
        return self.rx.popleft() if self.rx else None

    def shutdown(self):
        self.shutdown_called = True


def motor_config(**overrides):
    config = {
        "enabled": True,
        "interface": "virtual",
        "channel": "vcan0",
        "bitrate": 1_000_000,
        "fd": False,
        "data_bitrate": 5_000_000,
        "command_id": 0x001,
        "ack_id": 0x101,
        "speed_id": 0x301,
        "feedback_id": 0x501,
        "raw_per_rpm": 500.0,
        "command_period_s": 0.02,
        "handshake_timeout_s": 0.2,
        "receive_timeout_s": 0.01,
        "stop_hold_s": 0.02,
    }
    config.update(overrides)
    return config


class CanSpeedMotorTests(unittest.TestCase):
    def test_handshake_and_speed_frames(self):
        bus = FakeBus()
        motor = CanSpeedMotor(motor_config(), bus_factory=lambda config: bus)
        self.assertTrue(motor.connect())
        self.assertEqual(bus.sent[:2], [(0x001, b"\x02\x49\x00"), (0x001, b"\x02\x30\x02")])

        motor.set_speed_rpm(10)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not any(fid == 0x301 for fid, _ in bus.sent):
            time.sleep(0.005)
        speed_frames = [data for fid, data in bus.sent if fid == 0x301]
        self.assertTrue(speed_frames)
        self.assertEqual(speed_frames[0], bytes.fromhex("88 13 00 00"))

        motor.stop()
        speed_frames = [data for fid, data in bus.sent if fid == 0x301]
        self.assertEqual(speed_frames[-1], bytes.fromhex("00 00 00 00"))
        motor.disconnect()
        self.assertTrue(bus.shutdown_called)

    def test_negative_speed_is_twos_complement(self):
        motor = CanSpeedMotor(motor_config(), bus_factory=lambda config: FakeBus())
        self.assertEqual(motor.rpm_to_raw(-10), -5000)
        self.assertEqual(motor.rpm_to_raw(-10).to_bytes(4, "little", signed=True), bytes.fromhex("78 EC FF FF"))


class FakeMotor:
    def __init__(self):
        self.calls = []
        self.connected = False

    def connect(self):
        self.connected = True
        return True

    def disconnect(self):
        self.connected = False

    def run_speed_rpm(self, rpm, duration_s):
        self.calls.append((rpm, duration_s))
        return True

    def stop(self):
        return None


class GripperTests(unittest.TestCase):
    def test_open_close_use_configured_speed_and_duration(self):
        motor = FakeMotor()
        gripper = Gripper(motor)
        self.assertTrue(gripper.connect())
        self.assertTrue(gripper.open())
        self.assertTrue(gripper.close())
        self.assertEqual(motor.calls[0][0], gripper.config["open_speed_rpm"])
        self.assertEqual(motor.calls[1][0], gripper.config["close_speed_rpm"])
        self.assertEqual(motor.calls[0][1], gripper.config["open_duration_s"])

    def test_missing_motor_fails_closed(self):
        gripper = Gripper()
        self.assertFalse(gripper.available)
        self.assertFalse(gripper.connect())


if __name__ == "__main__":
    unittest.main()
