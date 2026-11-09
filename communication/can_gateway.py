"""Configurable MQTT-to-CAN device gateway adapters.

The hardware reply confirms that the supplier owns the MQTT-to-CAN bridge,
but it does not include its concrete topics or acknowledgement schema.  This
module keeps that boundary configurable and fails closed when the topics are
not supplied.  Once the supplier publishes the exact contract, only the
payload mapping in this adapter should need adjustment.
"""

import json
import threading
import uuid
from typing import Any, Dict, Optional

try:
    import paho.mqtt.client as mqtt
except ImportError as exc:  # pragma: no cover - optional hardware dependency
    mqtt = None
    PAHO_IMPORT_ERROR = exc
else:
    PAHO_IMPORT_ERROR = None

from gripper.gripper import Gripper


class MqttCanTransport:
    def __init__(
        self,
        *,
        host: str,
        port: int,
        command_topic: Optional[str],
        response_topic: Optional[str],
        device: str,
        username: Optional[str] = None,
        password: Optional[str] = None,
        keepalive_s: int = 30,
        timeout_s: float = 5.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.command_topic = command_topic
        self.response_topic = response_topic
        self.device = device
        self.username = username
        self.password = password
        self.keepalive_s = int(keepalive_s)
        self.timeout_s = float(timeout_s)
        self.client = None
        self._connected = threading.Event()
        self._pending: Dict[str, Dict[str, Any]] = {}
        self._lock = threading.RLock()

    def connect(self) -> bool:
        if mqtt is None:
            raise RuntimeError("paho-mqtt is required for the CAN gateway") from PAHO_IMPORT_ERROR
        if not self.command_topic or not self.response_topic:
            raise RuntimeError(
                f"{self.device} CAN gateway command_topic and response_topic must be configured"
            )
        client_id = f"target-recognition-can-{self.device}-{uuid.uuid4().hex[:8]}"
        self.client = mqtt.Client(client_id=client_id, clean_session=True)
        if self.username:
            self.client.username_pw_set(self.username, self.password)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self.client.connect(self.host, self.port, self.keepalive_s)
        self.client.loop_start()
        if not self._connected.wait(self.timeout_s):
            self.disconnect()
            return False
        return True

    def disconnect(self) -> None:
        self._connected.clear()
        if self.client is not None:
            try:
                self.client.loop_stop()
                self.client.disconnect()
            finally:
                self.client = None

    def request(self, command: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        if self.client is None or not self._connected.is_set():
            raise RuntimeError(f"{self.device} CAN gateway is not connected")
        request_id = str(uuid.uuid4())
        waiter = {"event": threading.Event(), "response": None}
        with self._lock:
            self._pending[request_id] = waiter
        body = {"request_id": request_id, "device": self.device, **command}
        info = self.client.publish(self.command_topic, json.dumps(body, ensure_ascii=False), qos=1)
        if getattr(info, "rc", 0) != 0:
            with self._lock:
                self._pending.pop(request_id, None)
            return None
        try:
            if waiter["event"].wait(self.timeout_s):
                return waiter["response"]
            return None
        finally:
            with self._lock:
                self._pending.pop(request_id, None)

    def _on_connect(self, client: Any, userdata: Any, flags: Any, rc: int) -> None:
        if rc == 0:
            client.subscribe(self.response_topic, qos=1)
            self._connected.set()

    def _on_disconnect(self, client: Any, userdata: Any, rc: int) -> None:
        self._connected.clear()

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        try:
            response = json.loads(msg.payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        request_id = response.get("request_id") or response.get("correlation_id")
        if not request_id:
            return
        with self._lock:
            waiter = self._pending.get(str(request_id))
            if waiter is None:
                return
            waiter["response"] = response
            waiter["event"].set()


class CanMqttGripper(Gripper):
    """Gripper implementation backed by the configurable CAN gateway."""

    def __init__(self, transport: MqttCanTransport):
        super().__init__(transport=transport)


class CanMqttLight:
    """Switch-only light adapter backed by the configurable CAN gateway."""

    def __init__(self, transport: MqttCanTransport):
        self.transport = transport

    def connect(self) -> bool:
        return self.transport.connect()

    def disconnect(self) -> None:
        self.transport.disconnect()

    def set_light(self, on: bool) -> bool:
        response = self.transport.request({"command": "set", "on": bool(on)})
        if not response:
            return False
        return bool(response.get("accepted", response.get("success", response.get("set_state", False))))
