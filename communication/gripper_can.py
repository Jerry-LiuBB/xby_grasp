"""CAN speed-mode driver for the sample-can gripper motor.

The frame sequence was verified on site with the USBCANFD-200U adapter:

* ``0x001 02 49 00`` close IAP online update, acknowledged by ``0x101 02 49 01``
* ``0x001 02 30 02`` select speed mode, acknowledged by ``0x101 02 30 01``
* ``0x301 <int32 LE>`` speed command, sent cyclically every 20 ms
* ``0x501`` motor feedback (format supplied by the vendor; kept raw)

10 RPM is encoded as ``0x00001388`` (5000), so one RPM is 500 raw units.
Positive RPM closes the fingers and negative RPM releases them.  The motor
has no documented position/limit feedback, therefore open/close is time
based (1 s) and always finishes with 0 RPM, which the controller requires
about one second after closing to avoid stalling.
"""

import os
import struct
import threading
import time
from typing import Any, Dict, Optional


class CanSpeedMotor:
    def __init__(self, config: Dict[str, Any], bus_factory=None) -> None:
        self.config = dict(config)
        self._bus_factory = bus_factory
        self._bus = None
        self._connected = False
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._sender = None
        self._listener = None
        self._target_raw = 0
        self._last_feedback: Optional[Dict[str, Any]] = None
        self._validate_config()

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------
    def connect(self) -> bool:
        with self._lock:
            if self._connected:
                return True
            self._bus = self._create_bus()
            try:
                self._handshake()
            except Exception:
                self._close_bus()
                raise
            self._stop_event.clear()
            self._listener = threading.Thread(target=self._receive_loop, name="gripper-can-rx", daemon=True)
            self._listener.start()
            self._connected = True
            return True

    def disconnect(self) -> None:
        with self._lock:
            if not self._connected and self._bus is None:
                return
            try:
                self.stop()
            except Exception:
                pass
            self._stop_event.set()
            if self._listener is not None:
                self._listener.join(timeout=1.0)
                self._listener = None
            self._close_bus()
            self._connected = False

    def _create_bus(self):
        if self._bus_factory is not None:
            return self._bus_factory(self.config)
        if self.config.get("interface") == "zlgcan":
            return self._create_zlgcan_bus()
        try:
            import can
        except ImportError as exc:  # pragma: no cover - dependency guard
            raise RuntimeError("python-can is required for the gripper CAN interface") from exc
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
        """Open a ZLG USBCANFD adapter through the bundled zlgcan-driver.

        The driver ships a 64-bit zlgcan.dll next to the zlgcan package, so the
        service can run in the normal 64-bit Python instead of ZCANPRO's 32-bit
        interpreter.  Messages stay python-can objects; frames are transmitted
        as CANFD with BRS when config ``fd`` is set.
        """
        try:
            import can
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

    def _close_bus(self) -> None:
        bus, self._bus = self._bus, None
        if bus is not None:
            try:
                bus.shutdown()
            except Exception:
                pass

    def _validate_config(self) -> None:
        for key in ("command_id", "ack_id", "speed_id", "feedback_id"):
            value = self.config.get(key)
            if not isinstance(value, int) or isinstance(value, bool) or not 0 <= value <= 0x1FFFFFFF:
                raise ValueError(f"{key} must be a valid 11/29-bit CAN identifier")
        period = float(self.config.get("command_period_s", 0.02))
        if not 0 < period <= 1.0:
            raise ValueError("command_period_s must be between 0 and 1 second")
        raw_per_rpm = float(self.config.get("raw_per_rpm", 500.0))
        if not raw_per_rpm > 0:
            raise ValueError("raw_per_rpm must be positive")

    # ------------------------------------------------------------------
    # protocol handshake
    # ------------------------------------------------------------------
    def _handshake(self) -> None:
        timeout = float(self.config.get("handshake_timeout_s", 1.0))
        self._send(self.config["command_id"], b"\x02\x49\x00")
        if not self._wait_ack(b"\x02\x49\x01", timeout):
            raise RuntimeError("gripper CAN handshake failed: no 0x101 / 02 49 01 response")
        self._send(self.config["command_id"], b"\x02\x30\x02")
        if not self._wait_ack(b"\x02\x30\x01", timeout):
            raise RuntimeError("gripper CAN speed-mode selection failed: no 0x101 / 02 30 01 response")

    def _wait_ack(self, expected: bytes, timeout_s: float) -> bool:
        deadline = time.monotonic() + max(0.0, timeout_s)
        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            message = self._bus.recv(remaining)
            if message is None:
                continue
            data = bytes(message.data)
            if message.arbitration_id == self.config["ack_id"] and data.startswith(expected):
                return True
        return False

    # ------------------------------------------------------------------
    # speed commands
    # ------------------------------------------------------------------
    def rpm_to_raw(self, rpm: float) -> int:
        raw = int(round(float(rpm) * float(self.config.get("raw_per_rpm", 500.0))))
        if not -0x80000000 <= raw <= 0x7FFFFFFF:
            raise ValueError("speed command exceeds int32 range")
        return raw

    def set_speed_rpm(self, rpm: float) -> None:
        if not self._connected or self._bus is None:
            raise RuntimeError("gripper CAN bus is not connected")
        self._target_raw = self.rpm_to_raw(rpm)
        if self._sender is None or not self._sender.is_alive():
            self._stop_event.clear()
            self._sender = threading.Thread(target=self._send_loop, name="gripper-can-tx", daemon=True)
            self._sender.start()

    def run_speed_rpm(self, rpm: float, duration_s: float) -> bool:
        """Run at a signed speed for a fixed time, then command 0 RPM."""
        if not self._connected or self._bus is None:
            raise RuntimeError("gripper CAN bus is not connected")
        self.set_speed_rpm(rpm)
        deadline = time.monotonic() + max(0.0, float(duration_s))
        while time.monotonic() < deadline:
            if self._stop_event.is_set():
                break
            time.sleep(min(0.02, max(0.0, deadline - time.monotonic())))
        self.stop()
        return True

    def stop(self) -> None:
        if self._bus is None:
            return
        self._target_raw = 0
        # Let the cyclic sender emit 0 RPM at least once.
        time.sleep(max(0.0, float(self.config.get("stop_hold_s", 0.1))))
        self._stop_event.set()
        sender, self._sender = self._sender, None
        if sender is not None and sender.is_alive():
            sender.join(timeout=1.0)
        try:
            self._send(self.config["speed_id"], struct.pack("<i", 0))
        except Exception:
            pass

    def _send_loop(self) -> None:
        period = float(self.config.get("command_period_s", 0.02))
        while not self._stop_event.is_set():
            try:
                self._send(self.config["speed_id"], struct.pack("<i", self._target_raw))
            except Exception:
                break
            self._stop_event.wait(period)

    def _send(self, arbitration_id: int, data: bytes) -> None:
        if self._bus is None:
            raise RuntimeError("gripper CAN bus is not created")
        message = _make_message(
            arbitration_id,
            data,
            is_fd=bool(self.config.get("fd", True)),
        )
        self._bus.send(message, timeout=float(self.config.get("handshake_timeout_s", 1.0)))

    # ------------------------------------------------------------------
    # feedback
    # ------------------------------------------------------------------
    def _receive_loop(self) -> None:
        timeout = float(self.config.get("receive_timeout_s", 0.1))
        while not self._stop_event.is_set():
            try:
                message = self._bus.recv(timeout)
            except Exception:
                break
            if message is None:
                continue
            if message.arbitration_id != self.config["feedback_id"]:
                continue
            data = bytes(message.data)
            decoded = {"data_hex": data.hex(" ")}
            if len(data) >= 4:
                decoded["value_le_i32"] = struct.unpack("<i", data[:4])[0]
            self._last_feedback = decoded

    def get_feedback(self) -> Optional[Dict[str, Any]]:
        return None if self._last_feedback is None else dict(self._last_feedback)

    @property
    def connected(self) -> bool:
        return self._connected


def _make_message(arbitration_id: int, data: bytes, is_fd: bool):
    try:
        import can
    except ImportError as exc:  # pragma: no cover - dependency guard
        raise RuntimeError("python-can is required for the gripper CAN interface") from exc
    return can.Message(
        arbitration_id=int(arbitration_id),
        data=bytearray(data),
        is_extended_id=int(arbitration_id) > 0x7FF,
        is_fd=bool(is_fd),
        bitrate_switch=bool(is_fd),
    )
