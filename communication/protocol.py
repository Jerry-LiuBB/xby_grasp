import json
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Dict, Optional


PROTOCOL_NAME = "xby.target_recognition.mqtt"
PROTOCOL_VERSION = "0.4"


def utc_timestamp() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds")


@dataclass(frozen=True)
class TopicFactory:
    module_id: str = "trm-001"
    base: str = "xby/target_recognition/v1"

    @property
    def prefix(self) -> str:
        return f"{self.base}/{self.module_id}"

    @property
    def subscribe_down(self) -> str:
        return f"{self.prefix}/down/#"

    @property
    def control_request(self) -> str:
        return f"{self.prefix}/down/control/request"

    @property
    def control_response(self) -> str:
        return f"{self.prefix}/up/control/response"

    @property
    def mode_set_request(self) -> str:
        return f"{self.prefix}/down/mode/set"

    @property
    def mode_response(self) -> str:
        return f"{self.prefix}/up/mode/response"

    @property
    def manual_joint_request(self) -> str:
        return f"{self.prefix}/down/manual/joint/request"

    @property
    def manual_joint_response(self) -> str:
        return f"{self.prefix}/up/manual/joint/response"

    @property
    def manual_jog_request(self) -> str:
        return f"{self.prefix}/down/manual/joint/jog/request"

    @property
    def manual_jog_response(self) -> str:
        return f"{self.prefix}/up/manual/joint/jog/response"

    @property
    def manual_gripper_request(self) -> str:
        return f"{self.prefix}/down/manual/gripper/request"

    @property
    def manual_gripper_response(self) -> str:
        return f"{self.prefix}/up/manual/gripper/response"

    @property
    def sample_can_request(self) -> str:
        return f"{self.prefix}/down/sample_can/request"

    @property
    def sample_can_response(self) -> str:
        return f"{self.prefix}/up/sample_can/response"

    @property
    def recognize_request(self) -> str:
        return f"{self.prefix}/down/task/recognize/request"

    @property
    def grasp_request(self) -> str:
        return f"{self.prefix}/down/task/grasp/request"

    @property
    def task_control_request(self) -> str:
        return f"{self.prefix}/down/task/control/request"

    @property
    def task_progress(self) -> str:
        return f"{self.prefix}/up/task/progress"

    @property
    def task_result(self) -> str:
        return f"{self.prefix}/up/task/result"

    @property
    def status_get(self) -> str:
        return f"{self.prefix}/down/status/get"

    @property
    def status(self) -> str:
        return f"{self.prefix}/up/status"

    @property
    def device_status(self) -> str:
        return f"{self.prefix}/up/device/status"

    @property
    def config_get(self) -> str:
        return f"{self.prefix}/down/config/get"

    @property
    def config_set(self) -> str:
        return f"{self.prefix}/down/config/set"

    @property
    def config_response(self) -> str:
        return f"{self.prefix}/up/config/response"

    @property
    def light_control(self) -> str:
        return f"{self.prefix}/down/light/control"

    @property
    def alarm(self) -> str:
        return f"{self.prefix}/up/alarm"

    @property
    def heartbeat(self) -> str:
        return f"{self.prefix}/up/heartbeat"

    @property
    def event(self) -> str:
        return f"{self.prefix}/up/event"


@dataclass
class MqttEnvelope:
    source: str
    target: str
    module_id: str
    message_type: str
    payload: Dict[str, Any]
    message_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    correlation_id: Optional[str] = None
    timestamp: str = field(default_factory=utc_timestamp)
    protocol: str = PROTOCOL_NAME
    version: str = PROTOCOL_VERSION

    def to_dict(self) -> Dict[str, Any]:
        body = {
            "protocol": self.protocol,
            "version": self.version,
            "message_id": self.message_id,
            "timestamp": self.timestamp,
            "source": self.source,
            "target": self.target,
            "module_id": self.module_id,
            "message_type": self.message_type,
            "payload": self.payload,
        }
        if self.correlation_id:
            body["correlation_id"] = self.correlation_id
        return body

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, separators=(",", ":"))

    @classmethod
    def from_json(cls, raw: bytes) -> "MqttEnvelope":
        data = json.loads(raw.decode("utf-8"))
        missing = [
            key
            for key in (
                "source",
                "target",
                "module_id",
                "message_type",
                "payload",
                "message_id",
                "timestamp",
            )
            if key not in data
        ]
        if missing:
            raise ValueError(f"missing envelope fields: {', '.join(missing)}")
        if data.get("protocol") != PROTOCOL_NAME:
            raise ValueError(f"unsupported protocol: {data.get('protocol')}")
        return cls(
            source=data["source"],
            target=data["target"],
            module_id=data["module_id"],
            message_type=data["message_type"],
            payload=data["payload"],
            message_id=data["message_id"],
            correlation_id=data.get("correlation_id"),
            timestamp=data["timestamp"],
            protocol=data.get("protocol", PROTOCOL_NAME),
            version=data.get("version", PROTOCOL_VERSION),
        )


def response_envelope(
    request: MqttEnvelope,
    payload: Dict[str, Any],
    message_type: str = "response",
) -> MqttEnvelope:
    return MqttEnvelope(
        source="target_recognition",
        target=request.source,
        module_id=request.module_id,
        message_type=message_type,
        correlation_id=request.message_id,
        payload=payload,
    )
