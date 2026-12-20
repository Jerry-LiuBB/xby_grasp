"""夹爪与灯光共用的手动控制 CAN 接口（机械臂手动接口需求V2）。

控制帧 0x204（8 字节，20 ms 周期，标准帧，Intel 小端）：

* Byte0 夹爪：0x0 无效 / 0x1 张开 / 0x2 闭合 / 0x3 停止
* Byte1 灯光：0x0 关闭 / 0x1 打开
* Byte2~7 预留

反馈帧 0x3B7 的字节定义与上述一致。

夹爪和灯光在同一帧里，所以这里统一保存两者的最新指令，由一个 20 ms 周期
线程持续发送；任一方状态变化会立即补发一帧，缩短响应延迟。
"""

import os
import threading
import time
from typing import Any, Dict, Optional

try:
    import can
except ImportError:  # pragma: no cover - dependency guard
    can = None


class ControlCanDevice:
    def __init__(self, config: Dict[str, Any], bus_factory=None) -> None:
        self.config = dict(config)
        self._bus_factory = bus_factory
        self._bus = None
        self._connected = False
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._sender: Optional[threading.Thread] = None
        self._listener: Optional[threading.Thread] = None
        self._gripper_code = 0
        self._light_code = 0
        self._last_feedback: Optional[Dict[str, Any]] = None
        self._feedback_at: Optional[float] = None
        self._validate_config()

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------
    def connect(self) -> bool:
        with self._lock:
            if self._connected:
                return True
            self._bus = self._create_bus()
            self._stop_event.clear()
            self._listener = threading.Thread(target=self._receive_loop, name="control-can-rx", daemon=True)
            self._sender = threading.Thread(target=self._send_loop, name="control-can-tx", daemon=True)
            self._listener.start()
            self._sender.start()
            self._connected = True
            return True

    def disconnect(self) -> None:
        with self._lock:
            if not self._connected and self._bus is None:
                return
            self._stop_event.set()
            for thread in (self._sender, self._listener):
                if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                    thread.join(timeout=1.0)
            self._sender = None
            self._listener = None
            bus, self._bus = self._bus, None
            if bus is not None:
                try:
                    bus.shutdown()
                except Exception:
                    pass
            self._connected = False

    def _create_bus(self):
        if self._bus_factory is not None:
            return self._bus_factory(self.config)
        if self.config.get("interface") == "zlgcan":
            return self._create_zlgcan_bus()
        if can is None:  # pragma: no cover - dependency guard
            raise RuntimeError("python-can is required for the manual control CAN interface")
        kwargs = {
            "interface": self.config["interface"],
            "channel": self.config["channel"],
            "bitrate": int(self.config["bitrate"]),
            "receive_own_messages": False,
        }
        if self.config.get("fd"):
            kwargs["fd"] = True
            kwargs["data_bitrate"] = int(self.config["data_bitrate"])
        kwargs.update(self.config.get("bus_kwargs") or {})
        return can.Bus(**kwargs)

    def _create_zlgcan_bus(self):
        """Open the ZLG USBCANFD-200U through the bundled zlgcan driver."""
        try:
            import zlgcan
            from zlgcan import ZCANDeviceType, ZCanBus, ZCanChlType
        except ImportError as exc:  # pragma: no cover - dependency guard
            raise RuntimeError(
                "zlgcan python-can driver not found (requires python-can, zlgcan "
                "and zlgcan_driver from .pydeps_cam)"
            ) from exc

        libpath = self.config.get("libpath")
        if not libpath:
            libpath = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(zlgcan.__file__))),
                "zlgcan_library",
            )
        fd = bool(self.config.get("fd", True))
        channel_cfg = {
            "chl_type": ZCanChlType.CANFD_ISO if fd else ZCanChlType.CAN,
            "bitrate": int(self.config["bitrate"]),
            "filter": 0xFF,
            "resistance": int(self.config.get("resistance", 1)),
        }
        if fd:
            channel_cfg["dbitrate"] = int(self.config["data_bitrate"])
        return ZCanBus(
            libpath=libpath,
            device_type=int(self.config.get("device_type", ZCANDeviceType.ZCAN_USBCANFD_200U)),
            device_index=int(self.config.get("device_index", 0)),
            configs=[channel_cfg],
        )

    def _validate_config(self) -> None:
        for key in ("control_id", "feedback_id"):
            value = self.config.get(key)
            if not isinstance(value, int) or isinstance(value, bool) or not 0 <= value <= 0x1FFFFFFF:
                raise ValueError(f"{key} must be a valid 11/29-bit CAN identifier")
        period = float(self.config.get("command_period_s", 0.02))
        if not 0 < period <= 1.0:
            raise ValueError("command_period_s must be between 0 and 1 second")
        if not self.config.get("gripper_codes"):
            raise ValueError("gripper_codes must map none/open/close/stop")
        if not self.config.get("light_codes"):
            raise ValueError("light_codes must map off/on")

    # ------------------------------------------------------------------
    # commands
    # ------------------------------------------------------------------
    def set_gripper(self, command: str) -> bool:
        code = (self.config.get("gripper_codes") or {}).get(str(command).strip().lower())
        if code is None:
            raise ValueError(f"unsupported gripper command: {command}")
        with self._lock:
            self._gripper_code = int(code)
            self._send_frame()
        return True

    def set_light(self, on: bool) -> bool:
        key = "on" if on else "off"
        code = (self.config.get("light_codes") or {}).get(key, 0)
        with self._lock:
            self._light_code = int(code)
            self._send_frame()
        return True

    def _send_frame(self) -> None:
        if self._bus is None:
            raise RuntimeError("manual control CAN bus is not connected")
        data = bytes([self._gripper_code & 0xFF, self._light_code & 0xFF, 0, 0, 0, 0, 0, 0])
        self._bus.send(
            _make_message(self.config["control_id"], data, is_fd=bool(self.config.get("fd", True))),
            timeout=float(self.config.get("send_timeout_s", 0.1)),
        )

    def _send_loop(self) -> None:
        period = float(self.config.get("command_period_s", 0.02))
        while not self._stop_event.is_set():
            try:
                with self._lock:
                    self._send_frame()
            except Exception:
                break
            self._stop_event.wait(period)

    # ------------------------------------------------------------------
    # feedback (0x3B7)
    # ------------------------------------------------------------------
    def _receive_loop(self) -> None:
        timeout = float(self.config.get("receive_timeout_s", 0.1))
        while not self._stop_event.is_set():
            try:
                message = self._bus.recv(timeout)
            except Exception:
                break
            if message is None or message.arbitration_id != self.config["feedback_id"]:
                continue
            data = bytes(message.data)
            feedback: Dict[str, Any] = {"data_hex": data.hex(" ")}
            if len(data) >= 1:
                feedback["gripper"] = data[0]
            if len(data) >= 2:
                feedback["light"] = data[1]
            self._last_feedback = feedback
            self._feedback_at = time.monotonic()

    def get_feedback(self) -> Optional[Dict[str, Any]]:
        if self._last_feedback is None:
            return None
        feedback = dict(self._last_feedback)
        if self._feedback_at is not None:
            feedback["age_s"] = round(time.monotonic() - self._feedback_at, 3)
        return feedback

    @property
    def connected(self) -> bool:
        return self._connected


def _make_message(arbitration_id: int, data: bytes, is_fd: bool):
    if can is None:  # pragma: no cover - dependency guard
        raise RuntimeError("python-can is required for the manual control CAN interface")
    return can.Message(
        arbitration_id=int(arbitration_id),
        data=bytearray(data),
        is_extended_id=int(arbitration_id) > 0x7FF,
        is_fd=bool(is_fd),
        bitrate_switch=bool(is_fd),
    )
