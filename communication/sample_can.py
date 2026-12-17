"""Sample-can actuator for the 20261203 MQTT interface.

Each action sends the tool-end power-on command (24 V), waits for the
action duration, then sends the power-off command (0 V):

* motor1_extend  -> 24 V, 1000 ms -> 0 V
* motor2_extend  -> 24 V, 1500 ms -> 0 V
* unlock         -> 24 V, 2000 ms -> 0 V
* motor1_retract -> 24 V, 2500 ms -> 0 V
* motor2_retract -> 24 V, 3000 ms -> 0 V

Implemented with ``rm_set_tool_voltage`` (0=0V, 1=5V, 2=12V, 3=24V).
"""

import threading
from typing import Any, Callable, Dict, Optional


class SampleCanDeviceError(RuntimeError):
    pass


class SampleCanBusyError(RuntimeError):
    pass


class SampleCanActuator:
    def __init__(self, config: Dict[str, Any], robot_provider: Callable[[], Optional[Any]]) -> None:
        self.config = dict(config)
        self._robot_provider = robot_provider
        self._lock = threading.Lock()
        self._cancel = threading.Event()

    def connect(self) -> bool:
        # The tool power command goes through the arm itself; the robot
        # handle is resolved lazily on every execute().
        return True

    def disconnect(self) -> None:
        self.stop()

    def _robot(self):
        robot = self._robot_provider()
        if robot is None:
            raise SampleCanDeviceError(
                "robot arm is not connected; the sample-can output needs the arm"
            )
        return robot

    def set_tool_power(self, robot, voltage_type: int) -> None:
        try:
            ok = robot.set_voltage(voltage_type)
        except Exception as exc:
            raise SampleCanDeviceError(f"set tool voltage failed: {exc}") from exc
        if not ok:
            raise SampleCanDeviceError(f"arm rejected tool voltage type {voltage_type}")

    def execute(self, action: str) -> bool:
        if not self._lock.acquire(blocking=False):
            raise SampleCanBusyError("previous sample-can action is still running")
        try:
            settings = self.config.get("actions", {}).get(action, {})
            duration_ms = int(settings.get("duration_ms", 0))
            max_timeout = float(self.config.get("operation_timeout_s", 10.0)) * 1000.0
            if duration_ms < 0 or duration_ms > max_timeout:
                raise SampleCanDeviceError(f"invalid pulse duration for action {action}")

            robot = self._robot()
            on_type = int(self.config.get("voltage_type", 3))
            off_type = int(self.config.get("voltage_off_type", 0))
            self._cancel.clear()
            self.set_tool_power(robot, on_type)
            try:
                if duration_ms:
                    self._cancel.wait(duration_ms / 1000.0)
            finally:
                self.set_tool_power(robot, off_type)
            return True
        finally:
            self._lock.release()

    def stop(self) -> None:
        self._cancel.set()
        robot = None
        try:
            robot = self._robot_provider()
        except Exception:
            robot = None
        if robot is not None:
            try:
                self.set_tool_power(robot, int(self.config.get("voltage_off_type", 0)))
            except Exception:
                pass

    @property
    def busy(self) -> bool:
        acquired = self._lock.acquire(blocking=False)
        if acquired:
            self._lock.release()
        return not acquired
