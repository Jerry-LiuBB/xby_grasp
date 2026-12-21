"""Tests for the single-file system config and the configurable health model."""
from pathlib import Path
import os
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication.health import DEVICE_NAMES, evaluate_health, required_devices  # noqa: E402
from config import config  # noqa: E402


class SystemConfigTests(unittest.TestCase):
    def test_system_json_is_the_single_source(self):
        self.assertTrue(os.path.exists(config.SYSTEM_CONFIG_PATH))
        self.assertEqual(config.SYSTEM_CONFIG_PATH, config.MANUAL_JOINT_CONFIG["target_file"])
        self.assertEqual(config.MANUAL_JOINT_CONFIG["section"], "manual_joint")

    def test_sections_exported(self):
        self.assertEqual(config.ROBOT_CONFIG["host"], "192.168.1.18")
        self.assertIn("required_devices", config.HEALTH_CONFIG)
        self.assertEqual(config.MODE_CONFIG["manual_joint_count"], 6)
        self.assertEqual(config.MQTT_CONFIG["module_id"], "trm-001")
        self.assertGreaterEqual(config.CONTROL_UDP_CONFIG["send_period_s"], 0)

    def test_relative_paths_expanded_to_project_root(self):
        path = config.DETECTRON2_CONFIG["custom_model_path"]
        self.assertTrue(os.path.isabs(path))
        self.assertTrue(path.startswith(config.PROJECT_ROOT))
        self.assertEqual(os.path.basename(path), "model_final.pth")
        for key in ("dataset_dir", "output_dir"):
            self.assertTrue(os.path.isabs(config.TRAIN_CONFIG[key]))

    def test_manual_joint_section_is_readable(self):
        from communication.manual_motion import load_joint_target

        target, error = load_joint_target(
            config.MANUAL_JOINT_CONFIG["target_file"],
            config.MANUAL_JOINT_CONFIG["section"],
        )
        self.assertIsNone(error)
        self.assertEqual(len(target["joints"]), 6)
        self.assertIsNotNone(target["speed"])


class HealthConfigTests(unittest.TestCase):
    def test_required_devices_ignores_unknown_names(self):
        self.assertEqual(
            required_devices({"required_devices": ["robot_arm", "camera", "foo"]}),
            ["robot_arm", "camera"],
        )
        self.assertTrue(all(name in DEVICE_NAMES for name in required_devices()))

    def test_all_required_online(self):
        health = evaluate_health(
            {"robot_arm": True, "camera": True, "gripper": False},
            {"required_devices": ["robot_arm", "camera"]},
        )
        self.assertTrue(health["required_ok"])
        self.assertEqual(health["failed"], [])

    def test_required_device_offline_marks_fault(self):
        health = evaluate_health(
            {"robot_arm": True, "camera": False, "gripper": True},
            {"required_devices": ["robot_arm", "camera"]},
        )
        self.assertFalse(health["required_ok"])
        self.assertEqual(health["failed"], ["camera"])

    def test_gripper_can_be_made_required(self):
        health = evaluate_health(
            {"robot_arm": True, "camera": True, "gripper": False},
            {"required_devices": ["robot_arm", "gripper"]},
        )
        self.assertFalse(health["required_ok"])
        self.assertEqual(health["failed"], ["gripper"])

    def test_empty_required_list_never_faults(self):
        health = evaluate_health(
            {"robot_arm": False, "camera": False, "gripper": False},
            {"required_devices": []},
        )
        self.assertTrue(health["required_ok"])
        self.assertEqual(health["required_devices"], [])


if __name__ == "__main__":
    unittest.main()
