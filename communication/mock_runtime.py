import threading
import time
from typing import Any, Dict, Optional

from .manual_motion import (
    load_joint_target,
    merge_mode_config,
    validate_jog_command,
    validate_manual_joint_command,
    validate_manual_motion_allowed,
    validate_mode_switch,
    validate_sample_can_action,
)
from .module_config import ModuleConfig
from .module_config import validate_light_command

try:
    from config.config import CAMERA_CONFIG, MANUAL_JOINT_CONFIG
except ImportError:  # pragma: no cover - direct module execution fallback
    CAMERA_CONFIG = {"width": 848, "height": 480, "fps": 90}
    MANUAL_JOINT_CONFIG = {"target_file": ""}


class MockRecognitionRuntime:
    """Hardware-free runtime used for MQTT integration tests and frontend联调."""

    def __init__(self, mode_config: Optional[Dict[str, Any]] = None) -> None:
        self.mode_config = merge_mode_config(mode_config)
        self.module_config = ModuleConfig()
        self.system_state = "idle"
        self.operation_mode = self.mode_config["default_mode"]
        self.current_task_id: Optional[str] = None
        self.current_joints = [0.0] * int(self.mode_config["manual_joint_count"])
        self.last_manual_motion: Optional[Dict[str, Any]] = None
        self.sample_can_state = {"online": False, "state": "mock", "busy": False, "last_action": None}
        self.gripper_state = {"online": False, "state": "mock", "fault": False, "last_action": None}
        self.light_state = {
            "online": False,
            "state": "mock",
            "on": False,
            "brightness_supported": False,
            "brightness": None,
        }
        self._lock = threading.RLock()
        self.started_at = time.monotonic()

    def set_mode(self, mode: str) -> Dict[str, Any]:
        """Switch between automatic vision tasks and manual joint control."""
        normalized, error = validate_mode_switch(
            mode,
            self.operation_mode,
            self.current_task_id,
            self.system_state,
            self.mode_config["allowed_modes"],
        )
        if error:
            return error

        with self._lock:
            self.operation_mode = normalized
            self.system_state = "idle"

        return {
            "accepted": True,
            "code": "ok",
            "mode": normalized,
            "message": f"operation mode switched to {normalized}",
        }

    def manual_joint_move(
        self,
        joints: Any,
        speed: Any = None,
        joint_unit: str = None,
        blend_radius: Any = None,
        block: Any = True,
    ) -> Dict[str, Any]:
        """Validate and simulate a manual joint-space command.

        The hardware runtime uses the same contract and forwards the validated
        values to RealManRobot.movej. Keeping validation here makes the mock
        service useful for frontend and MQTT integration tests.
        """
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error

        target_source = "request"
        if joints is None:
            target, error = load_joint_target(
                MANUAL_JOINT_CONFIG.get("target_file"), MANUAL_JOINT_CONFIG.get("section")
            )
            if error:
                return {**error, "mode": self.operation_mode}
            joints = target["joints"]
            speed = target["speed"] if speed is None else speed
            blend_radius = target["blend_radius"] if blend_radius is None else blend_radius
            target_source = "file"

        command, error = validate_manual_joint_command(
            joints, speed, joint_unit, blend_radius, self.mode_config
        )
        if error:
            return error

        with self._lock:
            self.current_joints = command["joints"]
            self.last_manual_motion = {**command, "block": True, "target_source": target_source}
            self.system_state = "idle"

        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "robot_result": "accepted",
            "target_source": target_source,
            "joints": command["joints"],
            "joint_unit": command["joint_unit"],
            "speed_percent": command["speed_percent"],
            "current_joints": list(self.current_joints),
        }

    def manual_jog(self, directions, speed=None, timeout_ms=None):
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error
        command, error = validate_jog_command(directions, speed, self.mode_config)
        if error:
            return error

        step = min(
            float(self.mode_config["manual_jog_max_step_deg"]),
            max(
                0.0,
                float(self.mode_config["manual_jog_deg_per_s_per_percent"])
                * command["speed_percent"]
                * float(self.mode_config["manual_jog_period_s"]),
            ),
        )
        with self._lock:
            for index, direction in enumerate(command["directions"]):
                if direction == "increase":
                    self.current_joints[index] += step
                elif direction == "decrease":
                    self.current_joints[index] -= step
            self.last_manual_motion = {**command, "block": False}
            self.system_state = "idle"

        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "directions": command["directions"],
            "speed_percent": command["speed_percent"],
            "current_joints": list(self.current_joints),
        }

    def gripper_control(self, action: Any) -> Dict[str, Any]:
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error
        command = str(action or "").strip().lower()
        if command not in ("open", "close", "stop"):
            return {
                "accepted": False,
                "code": "invalid_gripper_action",
                "mode": self.operation_mode,
                "message": "action must be one of: open, close, stop",
            }
        with self._lock:
            self.gripper_state["last_action"] = command
        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "action": command,
            "gripper_result": {"open": "opened", "close": "closed", "stop": "stopped"}[command],
        }

    def sample_can(self, action, timeout_ms=None):
        if self.system_state == "emergency_stop":
            return {"accepted": False, "code": "emergency_stop", "message": "reset the system first"}
        command, error = validate_sample_can_action(action)
        if error:
            return error
        if self.sample_can_state["busy"]:
            return {"accepted": False, "code": "can_busy", "message": "previous sample-can action is still running"}
        self.sample_can_state.update(busy=False, last_action=command["action"])
        return {
            "accepted": True,
            "code": "ok",
            "robot_result": "completed",
            "action": command["action"],
            "timeout_ms": timeout_ms,
        }

    def wait_manual_motion(self, timeout_s: float = 30.0) -> Dict[str, Any]:
        """Complete an asynchronous mock motion immediately."""
        with self._lock:
            self.system_state = "idle"
            return {
                "success": True,
                "robot_result": "completed",
                "current_joints": list(self.current_joints),
            }

    def get_config(self) -> Dict[str, Any]:
        return self.module_config.all()

    def set_config(self, updates: Dict[str, Any]):
        return self.module_config.apply(updates)

    def light_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        return self._apply_light(payload)

    def _apply_light(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        error, changes = validate_light_command(payload, supports_brightness=False)
        if error:
            return error
        self.light_state.update(changes)
        return {
            "accepted": True,
            "code": "ok",
            "message": "light state updated",
            "light": dict(self.light_state),
        }

    def control(self, command: str, parameters: Dict[str, Any]) -> Dict[str, Any]:
        if command == "set_mode":
            return self.set_mode(parameters.get("mode"))
        if command == "initialize":
            self.system_state = "idle"
        elif command == "start":
            self.system_state = "running"
        elif command == "stop":
            self.system_state = "idle"
            self.current_task_id = None
        elif command == "pause":
            self.system_state = "paused"
        elif command == "resume":
            self.system_state = "running"
        elif command == "reset":
            self.system_state = "idle"
            self.current_task_id = None
        elif command == "emergency_stop":
            self.system_state = "emergency_stop"
            self.sample_can_state["busy"] = False
        else:
            return {
                "accepted": False,
                "command": command,
                "status": self.system_state,
                "code": "invalid_command",
                "message": f"unsupported command: {command}",
            }

        return {
            "accepted": True,
            "command": command,
            "status": self.system_state,
            "mode": self.operation_mode,
            "code": "ok",
            "message": "command accepted",
            "parameters": parameters,
        }

    def status(self) -> Dict[str, Any]:
        return {
            "system_state": self.system_state,
            "operation_mode": self.operation_mode,
            "current_task_id": self.current_task_id,
            "current_joints": list(self.current_joints),
            "capabilities": {
                "automatic_recognition": True,
                "automatic_grasp": True,
                "manual_joint_control": True,
            },
            "uptime_s": int(time.monotonic() - self.started_at),
            "devices": {
                "depth_camera": {
                    "online": False,
                    "state": "mock",
                    "width": CAMERA_CONFIG.get("width", 848),
                    "height": CAMERA_CONFIG.get("height", 480),
                    "fps": CAMERA_CONFIG.get("fps", 90),
                    "depth_fps": CAMERA_CONFIG.get("depth_fps", CAMERA_CONFIG.get("fps", 90)),
                    "color_fps": CAMERA_CONFIG.get("color_fps", CAMERA_CONFIG.get("fps", 90)),
                },
                "global_camera": {"online": False, "state": "mock"},
                "light": dict(self.light_state),
                "robot_arm": {
                    "online": False,
                    "initialized": False,
                    "enabled": False,
                    "motion_state": "mock",
                    "fault": False,
                },
                "gripper": dict(self.gripper_state),
                "sample_can": dict(self.sample_can_state),
            },
            "algorithms": {
                "recognition": {
                    "state": "mock",
                    "model": "mask_rcnn",
                    "confidence_threshold": 0.7,
                },
                "localization": {"state": "mock"},
                "fusion": {"state": "mock", "sources": ["global_camera", "depth_camera"]},
            },
        }

    def recognize(self, request: Dict[str, Any]) -> Dict[str, Any]:
        if self.operation_mode != "auto":
            return {
                "task_id": request.get("task_id"),
                "task_type": request.get("task_type", "recognize"),
                "status": "rejected",
                "success": False,
                "failure_reason": "mode_mismatch",
                "message": "recognition tasks require automatic mode",
            }
        task_id = request.get("task_id", f"task-{int(time.time())}")
        task_type = request.get("task_type", "recognize")
        self.current_task_id = task_id
        result = {
            "task_id": task_id,
            "task_type": task_type,
            "status": "completed",
            "success": True,
            "duration_ms": 100,
            "recognition_result": {
                "detected": True,
                "target_count": 1,
                "targets": [
                    {
                        "target_id": "obj-001",
                        "class_id": 0,
                        "class_name": request.get("target_types", ["sample_can"])[0],
                        "confidence": 0.96,
                        "bbox": {"x": 420, "y": 260, "width": 115, "height": 180},
                        "pixel_center": {"u": 477, "v": 350},
                    }
                ],
            },
            "failure_reason": None,
        }
        if task_type == "hole_recognize":
            result["recognition_result"]["targets"][0]["keypoints"] = {
                "left_hole_center": {"x": 451, "y": 356, "score": 0.94, "visible": True},
                "right_hole_center": {"x": 505, "y": 356, "score": 0.93, "visible": True},
                "plate_top_left": {"x": 435, "y": 302, "score": 0.88, "visible": True},
                "plate_top_right": {"x": 522, "y": 303, "score": 0.87, "visible": True},
            }
            result["hole_grasp_result"] = {
                "available": True,
                "target_id": "obj-001",
                "hole_pair": {
                    "coordinate_frame": "robot_base",
                    "left_hole": {"x": 0.312, "y": -0.045, "z": 0.238, "unit": "m"},
                    "right_hole": {"x": 0.312, "y": 0.045, "z": 0.238, "unit": "m"},
                    "center": {"x": 0.312, "y": 0.0, "z": 0.238, "unit": "m"},
                    "hole_axis": {"x": 0.0, "y": 1.0, "z": 0.0},
                    "approach_normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "hole_distance_m": 0.09,
                },
                "confidence": 0.92,
            }
        self.current_task_id = None
        return result

    def grasp(self, request: Dict[str, Any]) -> Dict[str, Any]:
        if self.operation_mode != "auto":
            return {
                "task_id": request.get("task_id"),
                "task_type": request.get("task_type", "grasp"),
                "status": "rejected",
                "success": False,
                "failure_reason": "mode_mismatch",
                "message": "grasp tasks require automatic mode",
            }
        task_id = request.get("task_id", f"task-{int(time.time())}")
        task_type = request.get("task_type", "grasp")
        self.current_task_id = task_id
        hole_grasp_result = {
            "available": True,
            "target_id": request.get("target_id") or "obj-001",
            "hole_pair": {
                "coordinate_frame": "robot_base",
                "left_hole": {"x": 0.312, "y": -0.045, "z": 0.238, "unit": "m"},
                "right_hole": {"x": 0.312, "y": 0.045, "z": 0.238, "unit": "m"},
                "center": {"x": 0.312, "y": 0.0, "z": 0.238, "unit": "m"},
                "hole_axis": {"x": 0.0, "y": 1.0, "z": 0.0},
                "approach_normal": {"x": 1.0, "y": 0.0, "z": 0.0},
                "hole_distance_m": 0.09,
            },
            "pre_grasp_pose": {
                "coordinate_frame": "robot_base",
                "position": {"x": 0.232, "y": 0.0, "z": 0.238, "unit": "m"},
                "orientation": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "unit": "rad", "type": "euler_xyz"},
            },
            "grasp_pose": {
                "coordinate_frame": "robot_base",
                "position": {"x": 0.312, "y": 0.0, "z": 0.238, "unit": "m"},
                "orientation": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "unit": "rad", "type": "euler_xyz"},
            },
            "insert_pose": {
                "coordinate_frame": "robot_base",
                "position": {"x": 0.327, "y": 0.0, "z": 0.238, "unit": "m"},
                "orientation": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "unit": "rad", "type": "euler_xyz"},
            },
            "retreat_pose": {
                "coordinate_frame": "robot_base",
                "position": {"x": 0.192, "y": 0.0, "z": 0.238, "unit": "m"},
                "orientation": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "unit": "rad", "type": "euler_xyz"},
            },
            "retry_offsets": [
                {"dx": 0.0, "dy": 0.0, "dz": 0.0, "unit": "m"},
                {"dx": 0.0015, "dy": 0.0, "dz": 0.0, "unit": "m"},
                {"dx": -0.0015, "dy": 0.0, "dz": 0.0, "unit": "m"},
            ],
            "confidence": 0.92,
        }
        result = {
            "task_id": task_id,
            "task_type": task_type,
            "status": "completed",
            "success": True,
            "duration_ms": 300,
            "recognition_result": {"detected": True, "target_count": 1},
            "location_result": {
                "coordinate_frame": "robot_base",
                "position": {"x": 0.312, "y": -0.045, "z": 0.238, "unit": "m"},
                "orientation": {"roll": 0.0, "pitch": 0.12, "yaw": -0.03, "unit": "rad"},
                "confidence": 0.92,
                "fusion_sources": ["global_camera", "depth_camera"],
            },
            "grasp_result": {
                "target_id": request.get("target_id") or "obj-001",
                "robot_result": "completed",
                "gripper_result": "closed",
            },
            "hole_grasp_result": hole_grasp_result,
            "grasp_execution_result": {
                "second_detection_used": task_type == "hole_grasp",
                "retry_count": 0,
                "final_retry_offset": {"dx": 0.0, "dy": 0.0, "dz": 0.0, "unit": "m"},
                "robot_result": "completed",
                "gripper_result": "locked",
                "lift_result": "completed",
            },
            "failure_reason": None,
        }
        self.current_task_id = None
        return result

    def task_control(self, request: Dict[str, Any]) -> Dict[str, Any]:
        command = request.get("command")
        if command in {"cancel", "stop"}:
            self.current_task_id = None
            self.system_state = "idle"
            status = "cancelled" if command == "cancel" else "failed"
        elif command == "pause":
            self.system_state = "paused"
            status = "paused"
        elif command == "resume":
            self.system_state = "running"
            status = "running"
        else:
            return {
                "accepted": False,
                "code": "invalid_command",
                "message": f"unsupported task control command: {command}",
            }

        return {
            "accepted": True,
            "task_id": request.get("task_id"),
            "command": command,
            "status": status,
        }
