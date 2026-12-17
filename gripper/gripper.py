"""Gripper adapter on top of the CAN speed-mode motor driver.

The mechanism is a single motor: positive RPM opens the fingers, negative RPM
closes them.  Motion is time based because the supplied CAN protocol does not
document position or limit feedback.
"""

from typing import Any, Dict, Optional

from config.config import GRIPPER_CAN_CONFIG, GRIPPER_CONFIG


class Gripper:
    def __init__(self, motor: Optional[Any] = None):
        self.motor = motor
        self.config = dict(GRIPPER_CONFIG)
        self._connected = False

    @property
    def available(self) -> bool:
        return self.motor is not None

    def connect(self) -> bool:
        if self.motor is None:
            self._connected = False
            return False
        try:
            self._connected = bool(self.motor.connect())
        except Exception:
            self._connected = False
        return self._connected

    def disconnect(self) -> None:
        if self.motor is not None:
            try:
                self.motor.disconnect()
            except Exception:
                pass
        self._connected = False

    def run_speed_rpm(self, rpm: float, duration_s: float) -> bool:
        if not self._connected or self.motor is None:
            raise RuntimeError("gripper is not connected")
        return bool(self.motor.run_speed_rpm(rpm, duration_s))

    def open(self) -> bool:
        return self.run_speed_rpm(
            self.config["open_speed_rpm"],
            self.config["open_duration_s"],
        )

    def close(self) -> bool:
        return self.run_speed_rpm(
            self.config["close_speed_rpm"],
            self.config["close_duration_s"],
        )

    def stop(self) -> bool:
        if self.motor is None:
            return False
        self.motor.stop()
        return True

    def get_feedback(self) -> Optional[Dict[str, Any]]:
        if self.motor is None or not hasattr(self.motor, "get_feedback"):
            return None
        return self.motor.get_feedback()

    def __del__(self):
        self.disconnect()


def create_gripper() -> Gripper:
    if not GRIPPER_CAN_CONFIG.get("enabled"):
        return Gripper()
    from communication.gripper_can import CanSpeedMotor

    return Gripper(CanSpeedMotor(GRIPPER_CAN_CONFIG))
