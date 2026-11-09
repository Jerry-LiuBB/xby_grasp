import threading
import time
from typing import Any, Dict, Optional

from .manual_motion import (
    merge_mode_config,
    validate_manual_joint_command,
    validate_manual_motion_allowed,
    validate_mode_switch,
)
from .module_config import ModuleConfig, validate_light_command

try:
    from config.config import GRASP_CONFIG, MODE_CONFIG, OBJECT_CONFIG
except ImportError:  # pragma: no cover - keep module importable outside project scripts
    GRASP_CONFIG = {}
    OBJECT_CONFIG = {}
    MODE_CONFIG = {}


class HardwareRecognitionRuntime:
    """Runtime driving the real RealMan arm and vision pipeline.

    Same MQTT contract as MockRecognitionRuntime: automatic mode serves the
    vision recognition/grasp flow, manual mode forwards per-joint commands to
    RealManRobot.movej. Heavy hardware dependencies (pyrealsense2, Detectron2,
    Robotic_Arm SDK) are imported lazily so this module can be imported safely
    on any machine.

    The global camera (感知相机) and light device are optional injectables:
    they are initialized when provided and reported as offline otherwise.
    A global camera must implement `locate(color_image) -> {"position": {...},
    "confidence": float} | None`; a light device must implement
    `set_light(on: bool, brightness: int) -> bool`.
    """

    def __init__(
        self,
        mode_config: Optional[Dict[str, Any]] = None,
        robot: Optional[Any] = None,
        camera: Optional[Any] = None,
        gripper: Optional[Any] = None,
        detector: Optional[Any] = None,
        transform: Optional[Any] = None,
        global_camera: Optional[Any] = None,
        light_device: Optional[Any] = None,
    ) -> None:
        self.mode_config = merge_mode_config(mode_config or MODE_CONFIG)
        self.module_config = ModuleConfig()
        self.operation_mode = self.mode_config["default_mode"]
        self.system_state = "offline"
        self.current_task_id: Optional[str] = None
        self.current_joints = [0.0] * int(self.mode_config["manual_joint_count"])
        self.last_manual_motion: Optional[Dict[str, Any]] = None
        self.light_state = {"online": False, "on": False, "brightness": 0}
        self._lock = threading.RLock()
        self.started_at = time.monotonic()

        self._robot = robot
        self._camera = camera
        self._gripper = gripper
        self._detector = detector
        self._transform = transform
        self._global_camera = global_camera
        self._light_device = light_device
        self._device_errors: Dict[str, str] = {}
        self._robot_connected = False

    # ------------------------------------------------------------------
    # device wiring (lazy imports keep this module light)
    # ------------------------------------------------------------------
    def _ensure_robot(self) -> bool:
        if self._robot_connected:
            return True
        if self._robot is None:
            try:
                from robot.realman_robot import RealManRobot
            except Exception as exc:  # pragma: no cover - SDK missing
                self._device_errors["robot_arm"] = str(exc)
                return False
            self._robot = RealManRobot()
        if not self._robot.connect():
            self._device_errors["robot_arm"] = "failed to connect to RealMan arm"
            return False
        self._robot_connected = True
        self._device_errors.pop("robot_arm", None)
        return True

    def _ensure_gripper(self) -> bool:
        if self._gripper is not None:
            return True
        try:
            from gripper.gripper import Gripper
        except Exception as exc:  # pragma: no cover
            self._device_errors["gripper"] = str(exc)
            return False
        self._gripper = Gripper()
        return True

    def _ensure_camera(self) -> bool:
        if self._camera is not None:
            return True
        try:
            from camera.realsense_camera import RealSenseCamera
        except Exception as exc:  # pragma: no cover
            self._device_errors["depth_camera"] = str(exc)
            return False
        self._camera = RealSenseCamera()
        return True

    def _ensure_detector(self) -> bool:
        if self._detector is not None:
            return True
        try:
            from vision.object_detection import ObjectDetector
        except Exception as exc:  # pragma: no cover
            self._device_errors["recognition"] = str(exc)
            return False
        self._detector = ObjectDetector()
        self._detector.init_detector()
        return True

    def _ensure_transform(self) -> bool:
        if self._transform is not None:
            return True
        try:
            from utils.coordinate_transform import CoordinateTransform
        except Exception as exc:  # pragma: no cover
            self._device_errors["localization"] = str(exc)
            return False
        self._transform = CoordinateTransform()
        return True

    def initialize(self) -> Dict[str, Any]:
        """Connect depth camera, robot, gripper, detector plus optional
        global camera and light devices, per the integration agreement."""
        errors: Dict[str, str] = {}
        robot_ok = self._ensure_robot()
        if not robot_ok:
            errors["robot_arm"] = self._device_errors.get("robot_arm", "connect failed")

        gripper_ok = True
        if self._ensure_gripper():
            if not self._gripper.connect():
                gripper_ok = False
                errors["gripper"] = "connect failed"
            else:
                self._gripper.set_rm_plus_mode(115200)
        else:
            errors["gripper"] = self._device_errors.get("gripper", "import failed")

        camera_ok = True
        if self._ensure_camera():
            try:
                self._camera.init()
            except Exception as exc:
                camera_ok = False
                errors["depth_camera"] = str(exc)
        else:
            errors["depth_camera"] = self._device_errors.get("depth_camera", "import failed")

        detector_ok = self._ensure_detector()
        if not detector_ok:
            errors["recognition"] = self._device_errors.get("recognition", "init failed")
        elif camera_ok and hasattr(self._detector, "set_depth_scale") and hasattr(self._camera, "get_depth_scale"):
            self._detector.set_depth_scale(self._camera.get_depth_scale())

        if self._global_camera is not None:
            self._device_errors.pop("global_camera", None)
        else:
            errors["global_camera"] = "global camera device not provided (multi-source fusion disabled)"

        if self._light_device is not None:
            self.light_state["online"] = True
            self._device_errors.pop("light", None)
        else:
            errors["light"] = "light device not provided"

        self._device_errors = errors
        return {
            "robot_ok": robot_ok,
            "gripper_ok": gripper_ok,
            "camera_ok": camera_ok,
            "detector_ok": detector_ok,
            "global_camera_ok": self._global_camera is not None,
            "light_ok": self._light_device is not None,
            "errors": errors,
        }

    def _require_initialized(self, task_id: Optional[str], task_type: str) -> Optional[Dict[str, Any]]:
        if not self._robot_connected or self._camera is None or self._detector is None:
            return {
                "task_id": task_id,
                "task_type": task_type,
                "status": "rejected",
                "success": False,
                "failure_reason": "not_initialized",
                "message": "send control initialize before running automatic tasks",
            }
        return None

    def _deadline_ms(self, request: Dict[str, Any]) -> Optional[float]:
        timeout = request.get("timeout_ms")
        if timeout is None:
            timeout = self.module_config.get("task.default_timeout_ms")
        try:
            timeout = float(timeout)
        except (TypeError, ValueError):
            return None
        return timeout if timeout > 0 else None

    @staticmethod
    def _deadline_exceeded(deadline_ms: Optional[float], started: float) -> bool:
        return deadline_ms is not None and (time.monotonic() - started) * 1000.0 > deadline_ms

    # ------------------------------------------------------------------
    # mode switching and manual joint control
    # ------------------------------------------------------------------
    def set_mode(self, mode: str) -> Dict[str, Any]:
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
            self.system_state = "idle" if self.system_state != "offline" else "offline"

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
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error
        if "robot_arm" in self._device_errors:
            return {
                "accepted": False,
                "code": "robot_fault",
                "mode": self.operation_mode,
                "message": self._device_errors["robot_arm"],
            }

        command, error = validate_manual_joint_command(
            joints, speed, joint_unit, blend_radius, self.mode_config
        )
        if error:
            return error

        if not self._ensure_robot():
            return {
                "accepted": False,
                "code": "robot_not_connected",
                "message": self._device_errors.get("robot_arm", "failed to connect to RealMan arm"),
            }

        self.system_state = "manual_moving"
        try:
            ok = self._robot.movej(
                command["joints"],
                v=command["speed_percent"],
                r=command["blend_radius_percent"],
                block=1 if block else 0,
            )
        except Exception as exc:
            self.system_state = "idle"
            return {
                "accepted": False,
                "code": "motion_failed",
                "message": str(exc),
            }
        self.system_state = "idle"

        if not ok:
            return {
                "accepted": False,
                "code": "motion_failed",
                "message": "RealMan SDK rejected the joint motion",
            }

        current = self._robot.get_current_joint()
        if current:
            self.current_joints = [float(value) for value in current[: len(self.current_joints)]]

        with self._lock:
            self.last_manual_motion = {**command, "block": bool(block)}

        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "robot_result": "completed",
            "joints": command["joints"],
            "joint_unit": command["joint_unit"],
            "speed_percent": command["speed_percent"],
            "current_joints": list(self.current_joints),
        }

    # ------------------------------------------------------------------
    # system control
    # ------------------------------------------------------------------
    def control(self, command: str, parameters: Dict[str, Any]) -> Dict[str, Any]:
        if command == "set_mode":
            return self.set_mode(parameters.get("mode"))
        if command == "initialize":
            result = self.initialize()
            self.system_state = "idle" if result["robot_ok"] else "fault"
            return {
                "accepted": result["robot_ok"],
                "command": command,
                "status": self.system_state,
                "mode": self.operation_mode,
                "code": "ok" if result["robot_ok"] else "init_failed",
                "message": "hardware initialized" if result["robot_ok"] else "hardware init incomplete",
                "devices": result,
                "parameters": parameters,
            }
        if command == "emergency_stop":
            self.system_state = "emergency_stop"
            self.current_task_id = None
            if self._robot_connected:
                try:
                    self._robot.set_speed(1)
                except Exception:
                    pass
            return self._control_ok(command, parameters)

        if command == "start":
            if self.system_state == "offline":
                return {
                    "accepted": False,
                    "command": command,
                    "status": self.system_state,
                    "code": "not_initialized",
                    "message": "send control initialize first",
                }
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
        else:
            return {
                "accepted": False,
                "command": command,
                "status": self.system_state,
                "code": "invalid_command",
                "message": f"unsupported command: {command}",
            }

        return self._control_ok(command, parameters)

    def _control_ok(self, command: str, parameters: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "accepted": True,
            "command": command,
            "status": self.system_state,
            "mode": self.operation_mode,
            "code": "ok",
            "message": "command accepted",
            "parameters": parameters,
        }

    # ------------------------------------------------------------------
    # config and light interfaces
    # ------------------------------------------------------------------
    def get_config(self) -> Dict[str, Any]:
        return self.module_config.all()

    def set_config(self, updates: Dict[str, Any]):
        return self.module_config.apply(updates)

    def light_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        max_brightness = int(self.module_config.get("light.max_brightness", 100))
        error, changes = validate_light_command(payload, max_brightness)
        if error:
            return error

        if self._light_device is not None:
            on = changes.get("on", self.light_state["on"])
            brightness = changes.get("brightness", self.light_state["brightness"])
            try:
                ok = self._light_device.set_light(on, brightness)
            except Exception as exc:
                return {"accepted": False, "code": "light_device_error", "message": str(exc)}
            if not ok:
                return {"accepted": False, "code": "light_device_error", "message": "light device rejected the command"}
            self.light_state.update({"online": True, "on": on, "brightness": brightness})
        else:
            # No physical light device wired yet: keep and report the requested
            # state so the frontend can validate its control path.
            self.light_state.update(changes)
            self.light_state.setdefault("on", False)
            self.light_state.setdefault("brightness", 0)
            self.light_state["online"] = False

        return {
            "accepted": True,
            "code": "ok",
            "message": "light state updated",
            "light": dict(self.light_state),
        }

    # ------------------------------------------------------------------
    # status
    # ------------------------------------------------------------------
    def status(self) -> Dict[str, Any]:
        if self._robot_connected and self._robot is not None:
            try:
                joints = self._robot.get_current_joint()
                if joints:
                    self.current_joints = [float(value) for value in joints[: len(self.current_joints)]]
                pose = self._robot.get_current_pose()
            except Exception:
                joints = None
                pose = None
        else:
            joints = None
            pose = None

        return {
            "system_state": self.system_state,
            "operation_mode": self.operation_mode,
            "current_task_id": self.current_task_id,
            "current_joints": list(self.current_joints),
            "current_pose": pose,
            "capabilities": {
                "automatic_recognition": True,
                "automatic_grasp": True,
                "manual_joint_control": True,
            },
            "uptime_s": int(time.monotonic() - self.started_at),
            "devices": {
                "depth_camera": {
                    "online": self._camera is not None,
                    "state": "ready" if self._camera is not None else "offline",
                },
                "global_camera": {
                    "online": self._global_camera is not None,
                    "state": "ready" if self._global_camera is not None else "offline",
                },
                "light": {
                    "online": self._light_device is not None,
                    "state": "ready" if self._light_device is not None else "offline",
                    "on": self.light_state["on"],
                    "brightness": self.light_state["brightness"],
                },
                "robot_arm": {
                    "online": self._robot_connected,
                    "initialized": self._robot_connected,
                    "enabled": self._robot_connected,
                    "motion_state": self.system_state,
                    "fault": "robot_arm" in self._device_errors,
                },
                "gripper": {
                    "online": self._gripper is not None,
                    "state": "ready" if self._gripper is not None else "offline",
                    "fault": "gripper" in self._device_errors,
                },
            },
            "algorithms": {
                "recognition": {
                    "state": "ready" if self._detector is not None else "offline",
                    "model": "mask_rcnn",
                    "confidence_threshold": self.module_config.get("recognition.min_confidence"),
                },
                "localization": {"state": "ready" if self._transform is not None else "offline"},
                "fusion": {
                    "state": "ready" if self._global_camera is not None else "degraded",
                    "sources": ["global_camera", "depth_camera"] if self._global_camera is not None else ["depth_camera"],
                },
            },
            "device_errors": dict(self._device_errors),
        }

    # ------------------------------------------------------------------
    # automatic vision tasks
    # ------------------------------------------------------------------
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
        not_ready = self._require_initialized(task_id, task_type)
        if not_ready:
            return not_ready

        deadline_ms = self._deadline_ms(request)
        started = time.monotonic()
        self.current_task_id = task_id
        try:
            color_image, depth_image, _ = self._camera.get_frames()
            if color_image is None or depth_image is None:
                return self._task_failed(task_id, task_type, started, "camera_error", "failed to get camera frames")

            if self._deadline_exceeded(deadline_ms, started):
                return self._task_timeout(task_id, task_type, started)

            min_confidence = float(self.module_config.get("recognition.min_confidence"))
            requested_min = float((request.get("recognition") or {}).get("min_confidence", min_confidence))
            result, search_steps = self._detect_with_search(color_image, depth_image)
            if not result.get("detected"):
                return self._task_failed(task_id, task_type, started, "target_not_found", "no target detected")

            if result.get("score", 1.0) < requested_min:
                return self._task_failed(task_id, task_type, started, "confidence_low", "target confidence below threshold")

            center = result.get("contour_center", result["center"])
            robot_point = self._transform.pixel_to_robot(center[0], center[1], result["depth"])
            if robot_point is None:
                return self._task_failed(task_id, task_type, started, "localization_failed", "pixel to robot transform failed")

            fusion_sources, global_position = self._global_locate(color_image)

            return {
                "task_id": task_id,
                "task_type": task_type,
                "status": "completed",
                "success": True,
                "duration_ms": int((time.monotonic() - started) * 1000),
                "recognition_result": {
                    "detected": True,
                    "target_count": 1,
                    "search_steps": search_steps,
                    "targets": [
                        {
                            "target_id": "obj-001",
                            "class_id": 0,
                            "class_name": request.get("target_types", ["sample_can"])[0],
                            "confidence": result.get("score"),
                            "bbox": result.get("bbox"),
                            "pixel_center": {"u": center[0], "v": center[1]},
                        }
                    ],
                },
                "location_result": {
                    "coordinate_frame": "robot_base",
                    "position": {"x": robot_point[0], "y": robot_point[1], "z": robot_point[2], "unit": "m"},
                    "global_position": global_position,
                    "depth_m": result.get("depth"),
                    "confidence": result.get("score"),
                    "fusion_sources": fusion_sources,
                },
                "failure_reason": None,
            }
        except Exception as exc:
            return self._task_failed(task_id, task_type, started, "device_error", str(exc))
        finally:
            self.current_task_id = None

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
        not_ready = self._require_initialized(task_id, task_type)
        if not_ready:
            return not_ready

        deadline_ms = self._deadline_ms(request)
        started = time.monotonic()
        self.current_task_id = task_id
        try:
            color_image, depth_image, _ = self._camera.get_frames()
            if color_image is None or depth_image is None:
                return self._task_failed(task_id, task_type, started, "camera_error", "failed to get camera frames")

            if self._deadline_exceeded(deadline_ms, started):
                return self._task_timeout(task_id, task_type, started)

            result, search_steps = self._detect_with_search(color_image, depth_image)
            if not result.get("detected"):
                return self._task_failed(task_id, task_type, started, "target_not_found", "no target detected")

            center = result.get("contour_center", result["center"])
            robot_point = self._transform.pixel_to_robot(center[0], center[1], result["depth"])
            if robot_point is None:
                return self._task_failed(task_id, task_type, started, "localization_failed", "pixel to robot transform failed")

            pose_estimate = self._detector.estimate_pose(result, depth_image)
            orientation = [0.0, 0.0, 0.0]
            if pose_estimate is not None:
                orientation = [
                    pose_estimate["orientation"]["roll"],
                    pose_estimate["orientation"]["pitch"],
                    pose_estimate["orientation"]["yaw"],
                ]

            target_pose = [robot_point[0], robot_point[1], robot_point[2], *orientation]
            grasp_params = request.get("grasp") or {}
            approach_offset = float(grasp_params.get("approach_offset_m", self.module_config.get("grasp.approach_offset_m")))
            lift_offset = float(grasp_params.get("lift_offset_m", self.module_config.get("grasp.lift_offset_m")))
            move_speed = int(grasp_params.get("move_speed_percent", self.module_config.get("grasp.move_speed_percent")))
            grasp_speed = int(grasp_params.get("grasp_speed_percent", self.module_config.get("grasp.grasp_speed_percent")))

            approach_pose = self._transform.apply_offset(target_pose, offset_z=approach_offset)
            grasp_pose = self._transform.apply_offset(target_pose, offset_z=OBJECT_CONFIG.get("grip_offset_z", 0.10))
            lift_pose = self._transform.apply_offset(target_pose, offset_z=lift_offset)

            self._gripper.open()
            time.sleep(1)

            if self._deadline_exceeded(deadline_ms, started):
                return self._task_timeout(task_id, task_type, started)
            if not self._robot.movel(approach_pose, v=move_speed):
                return self._motion_failed(task_id, task_type, started, "move_to_approach_failed")

            if self._deadline_exceeded(deadline_ms, started):
                return self._task_timeout(task_id, task_type, started)
            if not self._robot.movel(grasp_pose, v=grasp_speed):
                return self._motion_failed(task_id, task_type, started, "move_to_grasp_failed")

            gripper_ok = self._gripper.close()
            time.sleep(2)

            if self._deadline_exceeded(deadline_ms, started):
                return self._task_timeout(task_id, task_type, started)
            if not self._robot.movel(lift_pose, v=move_speed):
                return self._motion_failed(task_id, task_type, started, "lift_failed")

            return {
                "task_id": task_id,
                "task_type": task_type,
                "status": "completed",
                "success": True,
                "duration_ms": int((time.monotonic() - started) * 1000),
                "recognition_result": {"detected": True, "target_count": 1, "search_steps": search_steps},
                "location_result": {
                    "coordinate_frame": "robot_base",
                    "position": {"x": robot_point[0], "y": robot_point[1], "z": robot_point[2], "unit": "m"},
                    "confidence": result.get("score"),
                    "fusion_sources": ["depth_camera"],
                },
                "grasp_result": {
                    "target_id": request.get("target_id") or "obj-001",
                    "robot_result": "completed",
                    "gripper_result": "closed" if gripper_ok else "unknown",
                },
                "grasp_execution_result": {
                    "second_detection_used": False,
                    "retry_count": 0,
                    "final_retry_offset": {"dx": 0.0, "dy": 0.0, "dz": 0.0, "unit": "m"},
                    "robot_result": "completed",
                    "gripper_result": "closed" if gripper_ok else "unknown",
                    "lift_result": "completed",
                },
                "failure_reason": None,
            }
        except Exception as exc:
            return self._task_failed(task_id, task_type, started, "device_error", str(exc))
        finally:
            self.current_task_id = None

    # ------------------------------------------------------------------
    # search strategy (航向偏差自主适应) and multi-source fusion hooks
    # ------------------------------------------------------------------
    def _detect_with_search(self, color_image, depth_image):
        """Detect the target; on failure rotate the yaw joint ±step to search.

        Returns (detection_result, search_steps_used).
        """
        result = self._detector.detect_object(color_image, depth_image)
        if result.get("detected"):
            return result, 0

        if not self.module_config.get("recognition.search_enabled"):
            return result, 0
        if not self._robot_connected:
            return result, 0

        step_deg = float(self.module_config.get("recognition.search_step_deg"))
        max_steps = int(self.module_config.get("recognition.search_max_steps"))
        yaw_index = int(self.module_config.get("recognition.search_yaw_joint_index"))
        joint_count = len(self.current_joints)
        if not 0 <= yaw_index < joint_count:
            return result, 0

        try:
            base_joints = self._robot.get_current_joint() or list(self.current_joints)
        except Exception:
            return result, 0

        used = 0
        for step in range(1, max_steps + 1):
            for direction in (1, -1):
                target = [float(value) for value in base_joints[:joint_count]]
                target[yaw_index] = target[yaw_index] + direction * step * step_deg
                if not self._robot.movej(target, v=10, r=0, block=1):
                    continue
                used += 1
                color_image, depth_image, _ = self._camera.get_frames()
                if color_image is None or depth_image is None:
                    continue
                result = self._detector.detect_object(color_image, depth_image)
                if result.get("detected"):
                    return result, used
        return result, used

    def _global_locate(self, color_image):
        """Query the global camera (感知相机) if available.

        Returns (fusion_sources, global_position_or_None). The injected global
        camera must implement locate(color_image) -> {"position": {"x","y","z"},
        "confidence": float} | None.
        """
        if self._global_camera is None:
            return ["depth_camera"], None
        try:
            result = self._global_camera.locate(color_image)
        except Exception:
            return ["depth_camera"], None
        if not result or not result.get("position"):
            return ["depth_camera"], None
        return ["global_camera", "depth_camera"], {
            "position": result["position"],
            "confidence": result.get("confidence"),
        }

    def _task_failed(
        self,
        task_id: Optional[str],
        task_type: str,
        started: float,
        reason: str,
        message: str,
    ) -> Dict[str, Any]:
        return {
            "task_id": task_id,
            "task_type": task_type,
            "status": "failed",
            "success": False,
            "duration_ms": int((time.monotonic() - started) * 1000),
            "failure_reason": reason,
            "message": message,
        }

    def _task_timeout(self, task_id: Optional[str], task_type: str, started: float) -> Dict[str, Any]:
        return self._task_failed(task_id, task_type, started, "task_timeout", "task exceeded its time budget")

    def _motion_failed(self, task_id: str, task_type: str, started: float, reason: str) -> Dict[str, Any]:
        return self._task_failed(task_id, task_type, started, reason, reason)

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
