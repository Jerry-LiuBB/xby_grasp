"""MQTT 20261203 additions: jog and sample_can contracts."""
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication.mock_runtime import MockRecognitionRuntime
from communication.mqtt_service import TargetRecognitionMqttService
from communication.protocol import MqttEnvelope, TopicFactory


class RecordingRuntime:
    asynchronous_tasks = False

    def __init__(self):
        self.jog_calls = []
        self.sample_calls = []

    def manual_jog(self, directions=None, speed=None, timeout_ms=None):
        self.jog_calls.append((directions, speed, timeout_ms))
        return {
            "accepted": True,
            "code": "ok",
            "mode": "manual",
            "directions": directions,
            "speed_percent": speed,
            "current_joints": [0.0] * 6,
        }

    def sample_can(self, action=None, timeout_ms=None):
        self.sample_calls.append((action, timeout_ms))
        return {
            "accepted": True,
            "code": "ok",
            "robot_result": "completed",
            "action": action,
            "timeout_ms": timeout_ms,
        }

    def status(self):
        return {"system_state": "idle"}


class MqttTopicTests(unittest.TestCase):
    def test_20261203_topics(self):
        topics = TopicFactory(module_id="trm-001")
        prefix = "xby/target_recognition/v1/trm-001"
        self.assertEqual(topics.manual_jog_request, f"{prefix}/down/manual/joint/jog/request")
        self.assertEqual(topics.manual_jog_response, f"{prefix}/up/manual/joint/jog/response")
        self.assertEqual(topics.sample_can_request, f"{prefix}/down/sample_can/request")
        self.assertEqual(topics.sample_can_response, f"{prefix}/up/sample_can/response")

    def test_dispatch_publishes_on_matching_response_topics(self):
        runtime = RecordingRuntime()
        service = TargetRecognitionMqttService.__new__(TargetRecognitionMqttService)
        service.runtime = runtime
        service.module_id = "test"
        service.topics = TopicFactory(module_id="test")
        service.published = []
        service.publish = lambda topic, envelope, **kwargs: service.published.append((topic, envelope.payload))
        service.publish_status = lambda **kwargs: None

        jog_request = MqttEnvelope(
            source="frontend",
            target="target_recognition",
            module_id="test",
            message_type="request",
            payload={
                "directions": ["increase", "hold", "decrease", "hold", "hold", "hold"],
                "speed_percent": 10,
                "timeout_ms": 15000,
            },
        )
        service._dispatch(service.topics.manual_jog_request, jog_request)
        topic, payload = service.published[-1]
        self.assertEqual(topic, service.topics.manual_jog_response)
        self.assertTrue(payload["accepted"])
        self.assertEqual(runtime.jog_calls[0][0], ["increase", "hold", "decrease", "hold", "hold", "hold"])
        self.assertEqual(runtime.jog_calls[0][1], 10)

        sample_request = MqttEnvelope(
            source="frontend",
            target="target_recognition",
            module_id="test",
            message_type="request",
            payload={"action": "motor1_extend", "timeout_ms": 15000},
        )
        service._dispatch(service.topics.sample_can_request, sample_request)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not any(
            topic == service.topics.sample_can_response for topic, _ in service.published
        ):
            time.sleep(0.01)
        topic, payload = service.published[-1]
        self.assertEqual(topic, service.topics.sample_can_response)
        self.assertTrue(payload["accepted"])
        self.assertEqual(runtime.sample_calls[0], ("motor1_extend", 15000))


class MockJogAndSampleCanTests(unittest.TestCase):
    def setUp(self):
        self.runtime = MockRecognitionRuntime()
        self.runtime.set_mode("manual")

    def test_jog_validation_codes(self):
        self.assertEqual(self.runtime.manual_jog(["increase"] * 5)["code"], "invalid_direction_count")
        self.assertEqual(self.runtime.manual_jog(["increase"] * 5 + ["bad"])["code"], "invalid_direction")
        self.assertEqual(self.runtime.manual_jog(["increase"] * 6, speed=99)["code"], "invalid_speed")
        response = self.runtime.manual_jog(["increase", "hold", "hold", "hold", "hold", "decrease"], speed=10)
        self.assertTrue(response["accepted"])
        self.assertGreater(response["current_joints"][0], 0)
        self.assertLess(response["current_joints"][5], 0)

    def test_jog_requires_manual_mode(self):
        self.runtime.set_mode("auto")
        self.assertEqual(self.runtime.manual_jog(["hold"] * 6)["code"], "mode_mismatch")

    def test_sample_can_actions(self):
        self.assertEqual(self.runtime.sample_can("unknown")["code"], "invalid_action")
        response = self.runtime.sample_can("unlock", timeout_ms=15000)
        self.assertTrue(response["accepted"])
        self.assertEqual(response["action"], "unlock")
        self.assertEqual(response["robot_result"], "completed")
        self.runtime.control("emergency_stop", {})
        self.assertEqual(self.runtime.sample_can("none")["code"], "emergency_stop")


if __name__ == "__main__":
    unittest.main()
