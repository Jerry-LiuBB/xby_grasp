"""夹爪控制：走手动接口 UDP 上报的夹爪指令。

机械臂手动接口需求V3 把夹爪字节指令定义为：
0x1 张开 / 0x2 闭合 / 0x3 停止；0x3B7 反馈帧增加到位状态：
0x4 张开到位 / 0x5 闭合到位。

开合不再使用固定延时后补发停止，而是发送张开/闭合指令后等待对应到位反馈；
等待超时则补发停止并返回 False。
"""

import time
from typing import Any, Dict, Optional

from config.config import CONTROL_UDP_CONFIG, GRIPPER_CONFIG

GRIPPER_OPEN_REACHED = 4
GRIPPER_CLOSE_REACHED = 5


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
        return self._move("open", GRIPPER_OPEN_REACHED)

    def close(self) -> bool:
        return self._move("close", GRIPPER_CLOSE_REACHED)

    def _move(self, command: str, reached_code: int) -> bool:
        if self.device is None:
            raise RuntimeError("gripper is not connected")
        timeout_s = max(0.0, float(self.config.get("feedback_timeout_s", 5.0)))
        started = time.monotonic()
        self.device.set_gripper(command)
        reached = bool(self.device.wait_for_gripper_state(
            (reached_code,), timeout_s=timeout_s, since=started,
        ))
        if not reached:
            # 未收到到位反馈时不能一直保持张开/闭合指令，超时后补发停止。
            try:
                self.device.set_gripper("stop")
            except Exception:
                pass
        return reached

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
