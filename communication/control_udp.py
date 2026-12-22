"""夹爪与灯光的手动控制 UDP2CAN 通道。

现场电脑无法使用 CAN 适配器时，把 0x2A4 手动控制 CAN 帧按《UDP2CAN 协议》
封装成 13 字节定长报文，用 UDP 发给 UDP2CAN 网关（默认 192.168.1.141:4001），
由网关转成 CAN 总线报文驱动夹爪与灯光。

13 字节帧格式（大端 / 网络字节序）：

* Byte 0     帧信息：``0x08`` 标准帧 / ``0x88`` 扩展帧
* Byte 1~4   CAN ID（32 位大端，标准帧高 21 位为 0）
* Byte 5~12  原始 CAN 数据场 ``DATA[0..7]``（不足 8 字节尾部补 0）

夹爪/灯光控制帧沿用机械臂手动接口需求V3 的字节语义：

* ``DATA[0]``：夹爪控制 0 无效 / 1 张开 / 2 闭合 / 3 停止
* ``DATA[1]``：灯光 0 关闭 / 1 打开
* ``DATA[2..7]``：预留 0

``0x3B7`` 反馈帧 ``DATA[0]``：0 无效 / 1 张开中 / 2 闭合中 / 3 停止 /
4 张开到位 / 5 闭合到位；``DATA[1]`` 为灯光反馈。

发送时机：连接即上报、指令变化立即补发、默认 20 ms 周期重发（与原 CAN 控制帧
一致）、断开补发停止。反馈帧由网关以同样的 13 字节格式回传，接收线程持续解析
（支持单个数据报携带 N × 13 字节的粘包），并支持等待夹爪到位反馈。
"""

import socket
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

FRAME_LEN = 13
STANDARD_FRAME = 0x08
EXTENDED_FRAME = 0x88
GRIPPER_STATE_OPEN = 1
GRIPPER_STATE_CLOSE = 2
GRIPPER_STATE_STOP = 3
GRIPPER_STATE_OPEN_REACHED = 4
GRIPPER_STATE_CLOSE_REACHED = 5
GRIPPER_FEEDBACK_STATES = {
    0: "invalid",
    1: "opening",
    2: "closing",
    3: "stopped",
    4: "open_reached",
    5: "close_reached",
}


def encode_frame(frame_info: int, can_id: int, data: bytes) -> bytes:
    """把一帧 CAN 报文封装成 UDP2CAN 的 13 字节格式。"""
    if len(data) > 8:
        raise ValueError("CAN data field must be at most 8 bytes")
    return (
        bytes([int(frame_info) & 0xFF])
        + int(can_id).to_bytes(4, "big")
        + bytes(data).ljust(8, b"\x00")
    )


def decode_frames(datagram: bytes) -> List[Tuple[int, int, bytes]]:
    """按 13 字节切分数据报，返回 [(frame_info, can_id, data8)]；尾部残片丢弃。"""
    frames = []
    for offset in range(0, len(datagram) - FRAME_LEN + 1, FRAME_LEN):
        chunk = datagram[offset:offset + FRAME_LEN]
        frames.append((chunk[0], int.from_bytes(chunk[1:5], "big"), chunk[5:FRAME_LEN]))
    return frames


class ControlUdpDevice:
    def __init__(self, config: Dict[str, Any], socket_factory=None) -> None:
        self.config = dict(config)
        self._socket_factory = socket_factory
        self._socket = None
        self._connected = False
        self._lock = threading.RLock()
        self._feedback_cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._sender: Optional[threading.Thread] = None
        self._receiver: Optional[threading.Thread] = None
        self._seq = 0
        self._gripper_code = int((self.config.get("gripper_codes") or {}).get("none", 0))
        self._light_code = int((self.config.get("light_codes") or {}).get("off", 0))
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
            factory = self._socket_factory or (
                lambda: socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            )
            self._socket = factory()
            local_port = int(self.config.get("local_port", 0) or 0)
            if local_port:
                self._socket.bind(("0.0.0.0", local_port))
            self._socket.settimeout(float(self.config.get("receive_timeout_s", 0.1)))
            self._stop_event.clear()
            if hasattr(self._socket, "recvfrom"):
                self._receiver = threading.Thread(
                    target=self._receive_loop, name="control-udp-rx", daemon=True
                )
                self._receiver.start()
            if float(self.config.get("send_period_s", 0.02)) > 0:
                self._sender = threading.Thread(
                    target=self._send_loop, name="control-udp-tx", daemon=True
                )
                self._sender.start()
            self._connected = True
            self._send_state()
            return True

    def disconnect(self) -> None:
        with self._lock:
            if not self._connected and self._socket is None:
                return
            try:
                self._gripper_code = int((self.config.get("gripper_codes") or {}).get("stop", 3))
                self._send_state()
            except Exception:
                pass
            self._stop_event.set()
            for thread in (self._sender, self._receiver):
                if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                    thread.join(timeout=1.0)
            self._sender = None
            self._receiver = None
            with self._feedback_cond:
                self._feedback_cond.notify_all()
            sock, self._socket = self._socket, None
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass
            self._connected = False

    def _validate_config(self) -> None:
        host = self.config.get("host")
        if not isinstance(host, str) or not host.strip():
            raise ValueError("control_udp.host must be a non-empty string")
        port = self.config.get("port")
        if not isinstance(port, int) or isinstance(port, bool) or not 0 < port < 65536:
            raise ValueError("control_udp.port must be between 1 and 65535")
        local_port = int(self.config.get("local_port", 0) or 0)
        if not 0 <= local_port < 65536:
            raise ValueError("control_udp.local_port must be between 0 and 65535")
        period = float(self.config.get("send_period_s", 0.02))
        if not 0 <= period <= 5.0:
            raise ValueError("control_udp.send_period_s must be between 0 and 5 seconds")
        frame_info = int(self.config.get("frame_info", STANDARD_FRAME))
        if frame_info not in (STANDARD_FRAME, EXTENDED_FRAME):
            raise ValueError("control_udp.frame_info must be 0x08 (standard) or 0x88 (extended)")
        max_id = 0x7FF if frame_info == STANDARD_FRAME else 0x1FFFFFFF
        for key in ("control_id", "feedback_id"):
            can_id = self.config.get(key)
            if can_id is None:
                continue
            if not isinstance(can_id, int) or isinstance(can_id, bool) or not 0 <= can_id <= max_id:
                raise ValueError(f"control_udp.{key} must be between 0 and 0x{max_id:X}")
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
            self._send_state()
        return True

    def set_light(self, on: bool) -> bool:
        code = (self.config.get("light_codes") or {}).get("on" if on else "off", 0)
        with self._lock:
            self._light_code = int(code)
            self._send_state()
        return True

    def current_frame(self) -> bytes:
        """当前夹爪/灯光状态的 13 字节 UDP2CAN 报文。"""
        data = bytes([self._gripper_code & 0xFF, self._light_code & 0xFF, 0, 0, 0, 0, 0, 0])
        return encode_frame(
            int(self.config.get("frame_info", STANDARD_FRAME)),
            int(self.config.get("control_id", 0x2A4)),
            data,
        )

    def _send_state(self) -> None:
        if self._socket is None:
            raise RuntimeError("manual control UDP socket is not connected")
        with self._lock:
            self._seq += 1
            frame = self.current_frame()
        self._socket.sendto(frame, (self.config["host"], int(self.config["port"])))

    def _send_loop(self) -> None:
        period = float(self.config.get("send_period_s", 0.02))
        while not self._stop_event.is_set():
            try:
                with self._lock:
                    self._send_state()
            except Exception:
                break
            self._stop_event.wait(period)

    # ------------------------------------------------------------------
    # feedback (optional: gateway replies 0x3B7 frames to local_port)
    # ------------------------------------------------------------------
    def _receive_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                data, _ = self._socket.recvfrom(2048)
            except socket.timeout:
                continue
            except Exception:
                break
            feedback = self.decode_datagram(data)
            if feedback is not None:
                with self._feedback_cond:
                    self._last_feedback = feedback
                    self._feedback_at = time.monotonic()
                    self._feedback_cond.notify_all()

    def decode_datagram(self, data: bytes) -> Optional[Dict[str, Any]]:
        """解析网关回传的 UDP2CAN 数据报，优先取 feedback_id 帧。"""
        frames = decode_frames(data)
        if not frames:
            return {"raw_hex": bytes(data).hex(" ")}
        feedback_id = self.config.get("feedback_id")
        for frame_info, can_id, payload in frames:
            if feedback_id is not None and can_id == int(feedback_id):
                return {
                    "can_id": can_id,
                    "frame": "extended" if frame_info & 0x80 else "standard",
                    "gripper": payload[0],
                    "gripper_state": GRIPPER_FEEDBACK_STATES.get(payload[0], "unknown"),
                    "light": payload[1],
                    "data_hex": payload.hex(" "),
                }
        frame_info, can_id, payload = frames[-1]
        return {
            "can_id": can_id,
            "frame": "extended" if frame_info & 0x80 else "standard",
            "data_hex": payload.hex(" "),
        }

    def get_feedback(self) -> Optional[Dict[str, Any]]:
        with self._feedback_cond:
            if self._last_feedback is None:
                return None
            feedback = dict(self._last_feedback)
            if self._feedback_at is not None:
                feedback["age_s"] = round(time.monotonic() - self._feedback_at, 3)
            return feedback

    def wait_for_gripper_state(self, target_codes, timeout_s: float = 5.0, since: Optional[float] = None) -> bool:
        """等待夹爪反馈进入目标状态（V3：4 张开到位 / 5 闭合到位）。

        ``since`` 为单调时间戳；只有在此之后收到的反馈才有效，避免上一次动作的
        残留反馈被误判为本次到位。
        """
        if isinstance(target_codes, int):
            targets = {target_codes}
        else:
            targets = {int(code) for code in target_codes}
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._feedback_cond:
            while True:
                feedback = self._last_feedback
                if (
                    feedback is not None
                    and feedback.get("gripper") in targets
                    and (
                        since is None
                        or (self._feedback_at is not None and self._feedback_at >= since)
                    )
                ):
                    return True
                if not self._connected:
                    return False
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._feedback_cond.wait(min(remaining, 0.05))

    @property
    def connected(self) -> bool:
        return self._connected
