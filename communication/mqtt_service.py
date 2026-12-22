import logging
import threading
import time
from typing import Any, Dict, Optional

try:
    import paho.mqtt.client as mqtt
except ImportError as exc:  # pragma: no cover - runtime dependency guard
    mqtt = None
    PAHO_IMPORT_ERROR = exc
else:
    PAHO_IMPORT_ERROR = None

from .mock_runtime import MockRecognitionRuntime
from .protocol import MqttEnvelope, TopicFactory, response_envelope


LOGGER = logging.getLogger(__name__)


class TargetRecognitionMqttService:
    def __init__(self, config: Dict[str, Any], runtime: Optional[Any] = None) -> None:
        if mqtt is None:
            raise RuntimeError("paho-mqtt is required. Install project requirements first.") from PAHO_IMPORT_ERROR

        self.config = config
        self.module_id = config.get("module_id", "trm-001")
        self.topics = TopicFactory(module_id=self.module_id, base=config.get("topic_base", "xby/target_recognition/v1"))
        self.runtime = runtime or MockRecognitionRuntime(mode_config=config.get("mode_config"))
        self.heartbeat_interval_s = float(config.get("heartbeat_interval_s", 2.0))
        self._heartbeat_seq = 0
        self._stop_event = threading.Event()
        self._automatic_lock = threading.Lock()
        self._automatic_requests = {}

        client_id = config.get("client_id") or f"target-recognition-{self.module_id}"
        self.client = mqtt.Client(client_id=client_id, clean_session=bool(config.get("clean_session", True)))
        username = config.get("username")
        password = config.get("password")
        if username:
            self.client.username_pw_set(username, password)

        will = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="event",
            payload={"system_state": "offline", "reason": "mqtt client disconnected unexpectedly"},
        )
        self.client.will_set(self.topics.status, will.to_json(), qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    def connect(self) -> None:
        self.client.connect(
            self.config.get("host", "127.0.0.1"),
            int(self.config.get("port", 1883)),
            int(self.config.get("keepalive_s", 30)),
        )

    def serve_forever(self) -> None:
        self.connect()
        self.client.loop_start()
        self.publish_status(retain=True)
        try:
            while not self._stop_event.wait(self.heartbeat_interval_s):
                self.publish_heartbeat()
        finally:
            self.stop()
            self.client.loop_stop()
            self.client.disconnect()
            if hasattr(self.runtime, "shutdown"):
                self.runtime.shutdown()

    def stop(self) -> None:
        self._stop_event.set()
        if getattr(self.runtime, "asynchronous_tasks", False):
            self.runtime.control("stop", {})

    def _on_connect(self, client: Any, userdata: Any, flags: Dict[str, Any], rc: int) -> None:
        if rc != 0:
            LOGGER.error("MQTT connect failed with rc=%s", rc)
            return
        LOGGER.info("MQTT connected; subscribing %s", self.topics.subscribe_down)
        client.subscribe(self.topics.subscribe_down, qos=1)

    def _on_disconnect(self, client: Any, userdata: Any, rc: int) -> None:
        LOGGER.warning("MQTT disconnected with rc=%s", rc)
        if getattr(self.runtime, "asynchronous_tasks", False):
            self.runtime.control("stop", {})

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        try:
            request = MqttEnvelope.from_json(msg.payload)
            self._dispatch(msg.topic, request)
        except Exception as exc:
            LOGGER.exception("failed to process MQTT message from %s", msg.topic)
            self.publish_alarm(
                {
                    "level": "error",
                    "fault_type": "invalid_message",
                    "fault_source": "mqtt",
                    "active": True,
                    "reason": str(exc),
                    "affects_task": False,
                }
            )

    def _dispatch(self, topic: str, request: MqttEnvelope, in_worker=False) -> None:
        if (not in_worker and getattr(self.runtime, "asynchronous_tasks", False)
                and topic in (self.topics.recognize_request, self.topics.grasp_request)):
            # Keep MQTT control/stop callbacks responsive during blocking SDK
            # moves. Repeated QoS1 tasks must not execute a second grasp.
            key = request.payload.get("task_id") or request.message_id
            if not isinstance(key, str):
                raise ValueError("task_id must be a string")
            if key in self._automatic_requests:
                result = self._automatic_requests[key]
                if result is None:
                    result = {"task_id": key, "status": "running", "success": False, "failure_reason": "duplicate_task_in_progress"}
                self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
                return
            if not self._automatic_lock.acquire(blocking=False):
                result = {"task_id": key, "status": "rejected", "success": False, "failure_reason": "task_busy"}
                self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
                return
            self._automatic_requests[key] = None
            def run():
                try:
                    self._dispatch(topic, request, in_worker=True)
                except Exception as exc:
                    result = {"task_id": key, "status": "failed", "success": False, "failure_reason": str(exc)}
                    self._automatic_requests[key] = result
                    self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
                finally:
                    while len(self._automatic_requests) > 100:
                        self._automatic_requests.pop(next(iter(self._automatic_requests)))
                    self._automatic_lock.release()
            threading.Thread(target=run, name=f"qr-task-{request.message_id[:8]}", daemon=True).start()
            return
        if topic == self.topics.control_request:
            payload = self.runtime.control(
                request.payload.get("command", ""),
                request.payload.get("parameters", {}),
            )
            self.publish(self.topics.control_response, response_envelope(request, payload), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.mode_set_request:
            payload = self.runtime.set_mode(request.payload.get("mode"))
            self.publish(self.topics.mode_response, response_envelope(request, payload), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.manual_joint_request:
            block = request.payload.get("block", True)
            payload = self.runtime.manual_joint_move(
                joints=request.payload.get("joints"),
                speed=request.payload.get("speed_percent", 10),
                joint_unit=request.payload.get("joint_unit", "deg"),
                blend_radius=request.payload.get("blend_radius_percent", 0),
                block=block,
            )
            self.publish(self.topics.manual_joint_response, response_envelope(request, payload), qos=1)
            self.publish_status(retain=True)
            if payload.get("accepted"):
                # 硬件侧在后台线程执行 movej，应答只表示指令已接受；
                # 实际的完成/失败通过 up/event 的 manual_motion_completed 通知。
                timeout_ms = request.payload.get("timeout_ms", 30000)
                threading.Thread(
                    target=self._wait_manual_motion,
                    args=(request, timeout_ms),
                    name=f"manual-motion-{request.message_id[:8]}",
                    daemon=True,
                ).start()
        elif topic == self.topics.manual_jog_request:
            payload = self.runtime.manual_jog(
                directions=request.payload.get("directions"),
                speed=request.payload.get("speed_percent", 10),
                timeout_ms=request.payload.get("timeout_ms", 15000),
            )
            self.publish(self.topics.manual_jog_response, response_envelope(request, payload), qos=1)
            if not payload.get("duplicate"):
                # 重复的拨杆状态只回执，不再重复读取位姿并发布 retained 状态，
                # 否则 10~20 Hz 的重发会把回调线程压垮。
                self.publish_status(retain=True)
        elif topic == self.topics.manual_gripper_request:
            payload = self.runtime.gripper_control(
                request.payload.get("action", request.payload.get("command"))
            )
            self.publish(self.topics.manual_gripper_response, response_envelope(request, payload), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.sample_can_request:
            # The pulse lasts up to 3 s.  Run it in a worker so stop and
            # emergency_stop messages can still be processed by paho.
            def run_sample() -> None:
                try:
                    payload = self.runtime.sample_can(
                        action=request.payload.get("action"),
                        timeout_ms=request.payload.get("timeout_ms", 15000),
                    )
                except Exception as exc:
                    LOGGER.exception("sample-can action failed")
                    payload = {"accepted": False, "code": "motion_failed", "message": str(exc)}
                self.publish(self.topics.sample_can_response, response_envelope(request, payload), qos=1)
                self.publish_status(retain=True)

            threading.Thread(
                target=run_sample,
                name=f"sample-can-{request.message_id[:8]}",
                daemon=True,
            ).start()
        elif topic == self.topics.status_get:
            self.publish_status(correlation_id=request.message_id, retain=True)
        elif topic == self.topics.recognize_request:
            self.publish_progress(request.payload.get("task_id"), "recognizing", 20, "目标识别")
            result = self.runtime.recognize(request.payload)
            if in_worker:
                self._automatic_requests[request.payload.get("task_id") or request.message_id] = result
            self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.grasp_request:
            self.publish_progress(request.payload.get("task_id"), "recognizing", 20, "目标识别")
            if not getattr(self.runtime, "asynchronous_tasks", False):
                self.publish_progress(request.payload.get("task_id"), "locating", 40, "目标定位和多源融合")
                self.publish_progress(request.payload.get("task_id"), "planning", 55, "抓取位姿和路径规划")
                self.publish_progress(request.payload.get("task_id"), "moving", 75, "机械臂运动")
            result = self.runtime.grasp(request.payload)
            if in_worker:
                self._automatic_requests[request.payload.get("task_id") or request.message_id] = result
            self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.task_control_request:
            result = self.runtime.task_control(request.payload)
            self.publish(self.topics.task_result, response_envelope(request, result, message_type="event"), qos=1)
            self.publish_status(retain=True)
        elif topic == self.topics.config_get:
            payload = {
                "accepted": True,
                "code": "ok",
                "config": self.runtime.get_config(),
            }
            self.publish(self.topics.config_response, response_envelope(request, payload), qos=1)
        elif topic == self.topics.config_set:
            updated, rejected = self.runtime.set_config(request.payload.get("config", {}))
            payload = {
                "accepted": not rejected,
                "code": "ok" if not rejected else "invalid_config",
                "updated": updated,
                "rejected": rejected,
                "config": self.runtime.get_config(),
            }
            self.publish(self.topics.config_response, response_envelope(request, payload), qos=1)
        elif topic == self.topics.light_control:
            payload = self.runtime.light_control(request.payload)
            self.publish(self.topics.config_response, response_envelope(request, payload), qos=1)
            self.publish_status(retain=True)
        else:
            payload = {
                "accepted": False,
                "code": "invalid_command",
                "message": f"unsupported topic: {topic}",
            }
            self.publish(self.topics.control_response, response_envelope(request, payload), qos=1)

    def publish(self, topic: str, envelope: MqttEnvelope, qos: int = 0, retain: bool = False) -> None:
        self.client.publish(topic, envelope.to_json(), qos=qos, retain=retain)

    def publish_status(self, correlation_id: Optional[str] = None, retain: bool = False) -> None:
        envelope = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="event",
            correlation_id=correlation_id,
            payload=self.runtime.status(),
        )
        self.publish(self.topics.status, envelope, qos=0, retain=retain)

    def publish_heartbeat(self) -> None:
        self._heartbeat_seq += 1
        envelope = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="heartbeat",
            payload={
                "state": self.runtime.status().get("system_state", "unknown"),
                "operation_mode": self.runtime.status().get("operation_mode", "auto"),
                "current_task_id": self.runtime.status().get("current_task_id"),
                "seq": self._heartbeat_seq,
                "unix_ms": int(time.time() * 1000),
            },
        )
        self.publish(self.topics.heartbeat, envelope, qos=0)

    def publish_progress(self, task_id: Optional[str], status: str, progress: int, stage: str) -> None:
        envelope = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="event",
            payload={
                "task_id": task_id,
                "task_type": "unknown",
                "status": status,
                "progress": progress,
                "stage": stage,
            },
        )
        self.publish(self.topics.task_progress, envelope, qos=0)

    def _wait_manual_motion(self, request: MqttEnvelope, timeout_ms: Any) -> None:
        """Publish the confirmed completion event for ``block=false`` moves."""
        try:
            timeout_s = max(0.1, float(timeout_ms) / 1000.0)
        except (TypeError, ValueError):
            timeout_s = 30.0

        try:
            if not hasattr(self.runtime, "wait_manual_motion"):
                result = {
                    "success": False,
                    "robot_result": "failed",
                    "code": "async_motion_unsupported",
                    "message": "runtime does not provide asynchronous motion monitoring",
                }
            else:
                result = self.runtime.wait_manual_motion(timeout_s=timeout_s)
        except Exception as exc:  # pragma: no cover - defensive hardware boundary
            LOGGER.exception("manual motion monitor failed")
            result = {
                "success": False,
                "robot_result": "failed",
                "code": "motion_failed",
                "message": str(exc),
            }

        success = bool(result.get("success"))
        payload = {
            "event": "manual_motion_completed",
            "command_id": request.payload.get("command_id"),
            "status": "completed" if success else "failed",
            "robot_result": "completed" if success else "failed",
            "accepted": success,
            "current_joints": result.get("current_joints"),
        }
        if not success:
            payload["code"] = result.get("code", "motion_failed")
            payload["message"] = result.get("message", "manual motion failed")

        envelope = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="event",
            correlation_id=request.message_id,
            payload=payload,
        )
        self.publish(self.topics.event, envelope, qos=0)
        self.publish_status(retain=True)

    def publish_alarm(self, payload: Dict[str, Any]) -> None:
        envelope = MqttEnvelope(
            source="target_recognition",
            target="frontend",
            module_id=self.module_id,
            message_type="alarm",
            payload=payload,
        )
        self.publish(self.topics.alarm, envelope, qos=1)
