"""Verify stop responsiveness and QoS1 duplicate handling without a broker."""
import threading
import unittest

from communication.mqtt_service import TargetRecognitionMqttService
from communication.protocol import MqttEnvelope, TopicFactory


class BlockingRuntime:
    asynchronous_tasks = True

    def __init__(self):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.calls = 0
        self.controls = []

    def grasp(self, request):
        self.calls += 1
        self.entered.set()
        if not self.release.wait(3):
            raise RuntimeError("Test worker was not released")
        return {"task_id": request["task_id"], "success": False, "status": "cancelled"}

    def control(self, command, parameters):
        self.controls.append(command)
        if command == "stop":
            self.release.set()
        return {"accepted": True}

    def status(self):
        return {"system_state": "idle"}


class QRMqttTests(unittest.TestCase):
    def setUp(self):
        self.runtime = BlockingRuntime()
        self.service = TargetRecognitionMqttService.__new__(TargetRecognitionMqttService)
        self.service.runtime = self.runtime
        self.service.module_id = "test"
        self.service.topics = TopicFactory(module_id="test")
        self.service._stop_event = threading.Event()
        self.service._automatic_lock = threading.Lock()
        self.service._automatic_requests = {}
        self.published = []
        self.service.publish = lambda topic, envelope, **kwargs: self.published.append((topic, envelope.payload))

    def tearDown(self):
        self.runtime.release.set()
        acquired = self.service._automatic_lock.acquire(timeout=3)
        if acquired:
            self.service._automatic_lock.release()
        self.assertTrue(acquired, "Background worker must finish")

    def request(self, payload):
        return MqttEnvelope(source="frontend", target="target_recognition", module_id="test",
                            message_type="request", payload=payload)

    def test_stop_is_processed_during_task_and_duplicates_do_not_repeat_grasp(self):
        request = self.request({"task_id": "one"})
        self.service._dispatch(self.service.topics.grasp_request, request)
        self.assertTrue(self.runtime.entered.wait(2))
        self.service._dispatch(self.service.topics.grasp_request, request)
        self.assertEqual(self.published[-1][1]["failure_reason"], "duplicate_task_in_progress")
        self.service._dispatch(self.service.topics.grasp_request, self.request({"task_id": "two"}))
        self.assertEqual(self.published[-1][1]["failure_reason"], "task_busy")
        self.service._dispatch(self.service.topics.control_request, self.request({"command": "stop"}))
        self.assertIn("stop", self.runtime.controls)
        self.assertTrue(self.service._automatic_lock.acquire(timeout=2))
        self.service._automatic_lock.release()
        self.service._dispatch(self.service.topics.grasp_request, request)
        self.assertEqual(self.published[-1][1]["status"], "cancelled")
        self.assertEqual(self.runtime.calls, 1)

    def test_disconnect_and_service_shutdown_interrupt_tasks(self):
        self.service._on_disconnect(None, None, 1)
        self.service.stop()
        self.assertEqual(self.runtime.controls, ["stop", "stop"])
        self.assertTrue(self.service._stop_event.is_set())


if __name__ == "__main__":
    unittest.main()
