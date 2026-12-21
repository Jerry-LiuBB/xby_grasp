"""夹爪控制：走手动接口 UDP 上报的夹爪指令。

机械臂手动接口需求V2 把夹爪从 CAN 速度模式舵机改成「控制接口」的字节指令：
0x1 张开 / 0x2 闭合 / 0x3 停止。现场电脑无法使用 CAN 时，这些指令以 UDP
JSON 上报给客户控制器，由控制器驱动夹爪。协议没有位置/限位反馈，开合行程
仍按时间估算，到时后自动补发停止，避免电机堵转。
"""

import time
from typing import Any, Dict, Optional

from config.config import CONTROL_UDP_CONFIG, GRIPPER_CONFIG


class Gripper:
    def __init__(self, device: Optional[Any] = None):
        self.device = device
        self.config = dict(GRIPPER_CONFIG)

    @property
    def available(self) -> bool:
        return self.device is not None

    def connect(self) -> bool:
        if self.device is None:
            return False
        try:
            return bool(self.device.connect())
        except Exception:
            return False

    def disconnect(self) -> None:
        if self.device is not None:
            try:
                self.device.disconnect()
            except Exception:
                pass

    def open(self) -> bool:
        return self._cycle("open", self.config["open_duration_s"])

    def close(self) -> bool:
        return self._cycle("close", self.config["close_duration_s"])

    def _cycle(self, command: str, duration_s: float) -> bool:
        if self.device is None:
            raise RuntimeError("gripper is not connected")
        self.device.set_gripper(command)
        time.sleep(max(0.0, float(duration_s)))
        self.device.set_gripper("stop")
        return True

    def stop(self) -> bool:
        if self.device is None:
            return False
        try:
            self.device.set_gripper("stop")
        except Exception:
            return False
        return True

    def get_feedback(self) -> Optional[Dict[str, Any]]:
        if self.device is None or not hasattr(self.device, "get_feedback"):
            return None
        return self.device.get_feedback()


def create_gripper() -> Gripper:
    """按 ``control_udp.enabled`` 创建夹爪；未启用时返回不可用夹爪。"""
    if not CONTROL_UDP_CONFIG.get("enabled"):
        return Gripper()
    from communication.control_udp import ControlUdpDevice

    return Gripper(ControlUdpDevice(CONTROL_UDP_CONFIG))
