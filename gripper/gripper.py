"""Adapter for the supplier MQTT-to-CAN gripper gateway.

The confirmed hardware interface is CAN via a supplier gateway.  The previous
implementation opened a raw TCP connection to the RealMan controller, which
does not match that interface.  A gateway transport is injected once its
concrete MQTT topic and payload contract is available.
"""

from typing import Any, Dict, Optional, Protocol

from config.config import GRIPPER_CONFIG


class GripperTransport(Protocol):
    def connect(self) -> bool: ...

    def disconnect(self) -> None: ...

    def request(self, command: Dict[str, Any]) -> Optional[Dict[str, Any]]: ...


class Gripper:
    def __init__(self, transport: Optional[GripperTransport] = None):
        self.transport = transport
        self.open_angle = GRIPPER_CONFIG["open_angle"]
        self.close_angle = GRIPPER_CONFIG["close_angle"]
        self._connected = False

    def connect(self):
        if self.transport is None:
            return False
        try:
            self._connected = bool(self.transport.connect())
        except Exception:
            self._connected = False
        return self._connected

    def disconnect(self):
        if self.transport is not None:
            self.transport.disconnect()
        self._connected = False

    def _send_command(self, command: Dict[str, Any]):
        if not self._connected or self.transport is None:
            raise RuntimeError("CAN gripper gateway is not connected")
        return self.transport.request(command)

    def hand_follow_angle(self, angle):
        if isinstance(angle, int):
            hand_angle = [angle]
        elif isinstance(angle, list):
            hand_angle = angle
        else:
            raise ValueError("angle must be int or list")

        command = {
            "command": "hand_follow_angle",
            "hand_angle": hand_angle,
        }

        response = self._send_command(command)
        return bool(response and response.get("set_state", response.get("accepted", False)))

    def open(self):
        return self.hand_follow_angle(self.open_angle)

    def close(self):
        return self.hand_follow_angle(self.close_angle)

    def set_angle(self, angle):
        return self.hand_follow_angle(angle)

    def get_state(self):
        return self._send_command({"command": "get_state"})

    def get_base_info(self):
        return self._send_command({"command": "get_base_info"})

    def set_rm_plus_mode(self, mode=115200):
        # Retained for source compatibility; CAN gateways do not use the
        # RealMan RM+ baud-rate command.
        return True

    def __del__(self):
        self.disconnect()
