import threading
import time
from typing import Any, Dict, Optional

from .health import evaluate_health
from .manual_motion import (
    load_joint_target,
    merge_mode_config,
    validate_jog_command,
    validate_manual_joint_command,
    validate_manual_motion_allowed,
    validate_mode_switch,
    validate_sample_can_action,
)
from .module_config import ModuleConfig, validate_light_command
from .sample_can import SampleCanBusyError, SampleCanDeviceError

try:
    from config.config import (
        CAMERA_CONFIG,
        CONTROL_UDP_CONFIG,
        GRASP_CONFIG,
        HEALTH_CONFIG,
        MANUAL_JOINT_CONFIG,
        MODE_CONFIG,
        OBJECT_CONFIG,
        SAMPLE_CAN_CONFIG,
    )
except ImportError:  # pragma: no cover - keep module importable outside project scripts
    CONTROL_UDP_CONFIG = {"enabled": False}
    HEALTH_CONFIG = {"required_devices": ["robot_arm", "camera"]}
    MANUAL_JOINT_CONFIG = {"target_file": "", "section": None}
    CAMERA_CONFIG = {"width": 848, "height": 480, "fps": 90}
    GRASP_CONFIG = {}
    OBJECT_CONFIG = {}
    MODE_CONFIG = {}
    SAMPLE_CAN_CONFIG = {"enabled": False}


class HardwareRecognitionRuntime:
    """Runtime driving the real RealMan arm and vision pipeline.

    Same MQTT contract as MockRecognitionRuntime: automatic mode serves the
    vision recognition/grasp flow, manual mode forwards per-joint commands to
    RealManRobot.movej. Heavy hardware dependencies (pyrealsense2, Detectron2,
    Robotic_Arm SDK) are imported lazily so this module can be imported safely
    on any machine.

    The gripper and the light share one UDP channel: the 0x2A4 frame (gripper
    in DATA[0], light in DATA[1]) is wrapped in the 13-byte UDP2CAN format and
    sent to the customer gateway (机械臂手动接口需求V2 + UDP2CAN协议).  The
    global camera and the sample-can actuator stay optional injectables, and
    the actuator still uses the arm's tool voltage.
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
        control_udp: Optional[Any] = None,
    ) -> None:
        self.mode_config = merge_mode_config(mode_config or MODE_CONFIG)
        self.module_config = ModuleConfig()
        self.operation_mode = self.mode_config["default_mode"]
        self.system_state = "offline"
        self.current_task_id: Optional[str] = None
        self.current_joints = [0.0] * int(self.mode_config["manual_joint_count"])
        self.last_manual_motion: Optional[Dict[str, Any]] = None
        self.light_state = {
            "online": False,
            "on": False,
            "brightness_supported": False,
            "brightness": None,
        }
        self._lock = threading.RLock()
        self.started_at = time.monotonic()

        self._robot = robot
        self._camera = camera
        self._gripper = gripper
        self._detector = detector
        self._transform = transform
        self._global_camera = global_camera
        self._light_device = None
        self._device_errors: Dict[str, str] = {}
        self._robot_connected = False
        self._gripper_connected = False
        self._control_udp = control_udp
        self._control_udp_connected = False
        self._manual_move: Optional[Dict[str, Any]] = None
        self._manual_move_thread: Optional[threading.Thread] = None
        self._jog: Optional[Any] = None
        self._last_jog_signature: Optional[Any] = None
        self._sample_can: Optional[Any] = None
        self._sample_can_connected = False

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

    def _ensure_control_udp(self) -> bool:
        """连接夹爪/灯光共用的 UDP 上报通道。"""
        if self._control_udp_connected:
            return True
        if self._control_udp is None:
            if not CONTROL_UDP_CONFIG.get("enabled"):
                self._device_errors["control_udp"] = (
                    "manual control UDP is disabled; set control_udp.enabled=true "
                    "and configure host/port"
                )
                return False
            try:
                from communication.control_udp import ControlUdpDevice

                self._control_udp = ControlUdpDevice(CONTROL_UDP_CONFIG)
            except Exception as exc:  # pragma: no cover - hardware boundary
                self._device_errors["control_udp"] = str(exc)
                return False
        try:
            connected = bool(self._control_udp.connect())
        except Exception as exc:  # pragma: no cover - hardware boundary
            self._control_udp_connected = False
            self._device_errors["control_udp"] = str(exc)
            return False
        if not connected:
            self._control_udp_connected = False
            self._device_errors["control_udp"] = "manual control UDP connect failed"
            return False
        self._control_udp_connected = True
        self._device_errors.pop("control_udp", None)
        return True

    def _ensure_gripper(self) -> bool:
        if self._gripper is not None:
            return True
        if not self._ensure_control_udp():
            self._device_errors["gripper"] = self._device_errors.get(
                "control_udp", "manual control UDP unavailable"
            )
            return False
        try:
            from gripper.gripper import Gripper

            self._gripper = Gripper(self._control_udp)
            return True
        except Exception as exc:  # pragma: no cover - hardware boundary
            self._device_errors["gripper"] = str(exc)
            return False

    def _ensure_sample_can(self) -> bool:
        if self._sample_can is not None and self._sample_can_connected:
            return True
        try:
            from communication.sample_can import SampleCanActuator

            if self._sample_can is None:
                self._sample_can = SampleCanActuator(
                    SAMPLE_CAN_CONFIG,
                    lambda: self._robot if self._robot_connected else None,
                )
            self._sample_can_connected = True
            self._device_errors.pop("sample_can", None)
            return True
        except Exception as exc:  # pragma: no cover - hardware boundary
            self._device_errors["sample_can"] = str(exc)
            return False

    def _control_udp_configured(self) -> bool:
        """夹爪/灯光 UDP 上报通道是否已启用。"""
        return bool(CONTROL_UDP_CONFIG.get("enabled"))

    def _ensure_light(self) -> bool:
        if self._light_device is not None:
            return True
        if not self._ensure_control_udp():
            self._device_errors["light"] = self._device_errors.get(
                "control_udp", "manual control UDP unavailable"
            )
            return False
        self._light_device = self._control_udp
        self.light_state["online"] = True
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
            try:
                gripper_connected = bool(self._gripper.connect())
            except Exception as exc:
                gripper_connected = False
                self._device_errors["gripper"] = str(exc)
            if not gripper_connected:
                gripper_ok = False
                errors["gripper"] = self._device_errors.get("gripper", "connect failed")
            else:
                self._gripper_connected = True
        else:
            gripper_ok = False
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

        light_ok = False
        if self._ensure_light():
            try:
                light_ok = bool(self._light_device.connect()) if hasattr(self._light_device, "connect") else True
            except Exception as exc:
                self._device_errors["light"] = str(exc)
                light_ok = False
            if light_ok:
                self.light_state["online"] = True
                self._device_errors.pop("light", None)
            else:
                errors["light"] = self._device_errors.get("light", "light UDP connect failed")
        else:
            errors["light"] = self._device_errors.get("light", "light device not provided")

        # The sample-can pulse is driven by the arm's own digital output, so
        # it is available as soon as the robot is connected.
        sample_can_ok = self._ensure_sample_can()
        if not sample_can_ok:
            errors["sample_can"] = self._device_errors.get("sample_can", "sample-can init failed")
        elif not robot_ok:
            errors["sample_can"] = "sample-can output needs the robot arm connection"

        if "control_udp" in self._device_errors:
            errors.setdefault("control_udp", self._device_errors["control_udp"])
        self._device_errors = errors
        health = evaluate_health(
            {"robot_arm": robot_ok, "camera": camera_ok, "gripper": gripper_ok}
        )
        return {
            "robot_ok": robot_ok,
            "gripper_ok": gripper_ok,
            "camera_ok": camera_ok,
            "detector_ok": detector_ok,
            "sample_can_ok": sample_can_ok,
            "global_camera_ok": self._global_camera is not None,
            "light_ok": light_ok,
            "health": health,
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
        if task_type in {"grasp", "hole_grasp"} and not self._gripper_connected:
            return {
                "task_id": task_id,
                "task_type": task_type,
                "status": "rejected",
                "success": False,
                "failure_reason": "gripper_failed",
                "message": "configure and connect the gripper UDP channel before grasping",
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
        """下发绝对关节目标；与拨杆点动相互独立，立即接管当前运动。

        目标角在后台线程里用阻塞 movej 执行，接口立即返回 accepted，完成或
        失败通过 up/event 的 manual_motion_completed 通知，避免阻塞 MQTT
        回调线程（否则运动期间急停和点动都无法被处理）。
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

        # 新目标优先：停掉正在运行的点动或上一次绝对运动。
        self._stop_manual_motion()

        target_deg = list(command["joints"])
        if command["joint_unit"] == "rad":
            target_deg = [value * 180.0 / 3.141592653589793 for value in target_deg]
        pending: Dict[str, Any] = {
            "target_joints_deg": target_deg,
            "started_at": time.monotonic(),
            "done": threading.Event(),
            "result": None,
        }
        with self._lock:
            self._manual_move = pending
            self.system_state = "manual_moving"
            self.last_manual_motion = {**command, "block": True, "target_source": target_source}
        self._manual_move_thread = threading.Thread(
            target=self._run_manual_move,
            args=(pending, command["joints"], command["speed_percent"], command["blend_radius_percent"]),
            name="manual-movej",
            daemon=True,
        )
        self._manual_move_thread.start()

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

    def _run_manual_move(self, pending: Dict[str, Any], joints: Any, speed: int, blend: int) -> None:
        """后台执行阻塞 movej，并在结束时写入完成结果。"""
        result: Dict[str, Any]
        try:
            ok = bool(self._robot.movej(joints, v=speed, r=blend, block=1))
            if ok:
                result = {"success": True, "robot_result": "completed"}
            else:
                result = {
                    "success": False,
                    "robot_result": "failed",
                    "code": "motion_failed",
                    "message": "RealMan SDK rejected the joint motion",
                }
        except Exception as exc:
            result = {
                "success": False,
                "robot_result": "failed",
                "code": "motion_failed",
                "message": str(exc),
            }

        try:
            current = self._robot.get_current_joint()
            if current:
                self.current_joints = [float(value) for value in current[: len(self.current_joints)]]
        except Exception:
            pass

        with self._lock:
            # 被新指令/点动接管时 _stop_manual_motion 已经写过结果。
            if not pending["done"].is_set():
                pending["result"] = {**result, "current_joints": list(self.current_joints)}
                pending["done"].set()
            if self._manual_move is pending:
                self._manual_move = None
                if self.system_state == "manual_moving":
                    self.system_state = "idle"

    def _manual_move_active(self) -> bool:
        pending = self._manual_move
        return pending is not None and not pending["done"].is_set()

    def _stop_manual_motion(self) -> None:
        """停止点动与正在执行的绝对运动；绝对运动记为被接管。"""
        self.stop_manual_jog()
        self._last_jog_signature = None
        with self._lock:
            pending, self._manual_move = self._manual_move, None
            thread, self._manual_move_thread = self._manual_move_thread, None
            if pending is not None and not pending["done"].is_set():
                pending["result"] = {
                    "success": False,
                    "robot_result": "failed",
                    "code": "motion_preempted",
                    "message": "manual motion superseded by a newer command",
                    "current_joints": list(self.current_joints),
                }
                pending["done"].set()
            if self.system_state in ("manual_moving", "manual_jogging"):
                self.system_state = "idle"
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            if self._robot_connected and self._robot is not None:
                try:
                    self._robot.stop_motion()
                except Exception:
                    pass
            thread.join(timeout=1.0)


    def manual_jog(self, directions: Any, speed: Any = None, timeout_ms: Any = None) -> Dict[str, Any]:
        """Start/update/stop continuous joint jog from lever directions."""
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error
        if self.system_state == "fault" or "robot_arm" in self._device_errors:
            return {
                "accepted": False,
                "code": "robot_fault",
                "mode": self.operation_mode,
                "message": self._device_errors.get("robot_arm", "robot is in fault state"),
            }
        command, error = validate_jog_command(directions, speed, self.mode_config)
        if error:
            return error
        if self._manual_move_active() or self.system_state == "manual_moving":
            # 点动优先：打断正在执行的绝对关节运动后立即接管。
            self._stop_manual_motion()
        if not self._ensure_robot():
            return {
                "accepted": False,
                "code": "robot_not_connected",
                "message": self._device_errors.get("robot_arm", "failed to connect to RealMan arm"),
            }

        try:
            if self._jog is None:
                from .jog_controller import ManualJogController

                self._jog = ManualJogController(
                    self._robot, self.mode_config, on_stop=self._on_jog_stopped
                )
            signature = (tuple(command["directions"]), int(command["speed_percent"]))
            active = any(direction != "hold" for direction in command["directions"])
            if signature == self._last_jog_signature and (not active or self._jog.running):
                # 前端以 10~20 Hz 重发同一拨杆状态：只刷新看门狗，不重复做重活。
                self._jog.touch()
                return {
                    "accepted": True,
                    "code": "ok",
                    "duplicate": True,
                    "mode": self.operation_mode,
                    "directions": command["directions"],
                    "speed_percent": command["speed_percent"],
                    "current_joints": list(self.current_joints),
                }
            self._last_jog_signature = signature
            self._jog.update(command["directions"], command["speed_percent"])
        except Exception as exc:
            self.system_state = "idle"
            return {
                "accepted": False,
                "code": "motion_failed",
                "mode": self.operation_mode,
                "message": str(exc),
            }

        if self._jog.last_error:
            self.system_state = "idle"
            return {
                "accepted": False,
                "code": self._jog.last_error,
                "mode": self.operation_mode,
                "message": "RealMan SDK rejected the jog step",
            }

        current = self._robot.get_current_joint()
        if current:
            self.current_joints = [float(value) for value in current[: len(self.current_joints)]]
        active = any(direction != "hold" for direction in command["directions"])
        self.system_state = "manual_jogging" if active else "idle"
        with self._lock:
            self.last_manual_motion = {**command, "block": False}

        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "directions": command["directions"],
            "speed_percent": command["speed_percent"],
            "current_joints": list(self.current_joints),
        }

    def sample_can(self, action: Any, timeout_ms: Any = None) -> Dict[str, Any]:
        """Execute one sample-can action and answer after its pulse finishes."""
        if self.system_state == "emergency_stop":
            return {"accepted": False, "code": "emergency_stop", "message": "reset the system first"}
        if self.system_state == "fault" or "robot_arm" in self._device_errors:
            return {"accepted": False, "code": "robot_fault", "message": "system is in fault state"}

        command, error = validate_sample_can_action(action)
        if error:
            return error
        if not self._ensure_sample_can():
            return {
                "accepted": False,
                "code": "device_not_connected",
                "message": self._device_errors.get("sample_can", "sample-can actuator is not connected"),
            }
        if self._sample_can.busy:
            return {"accepted": False, "code": "can_busy", "message": "previous sample-can action is still running"}

        try:
            ok = self._sample_can.execute(command["action"])
        except SampleCanBusyError as exc:
            return {"accepted": False, "code": "can_busy", "message": str(exc)}
        except SampleCanDeviceError as exc:
            return {"accepted": False, "code": "device_not_connected", "message": str(exc)}
        except Exception as exc:
            return {"accepted": False, "code": "motion_failed", "message": str(exc)}
        if not ok:
            return {"accepted": False, "code": "motion_failed", "message": "sample-can actuator rejected the action"}

        return {
            "accepted": True,
            "code": "ok",
            "robot_result": "completed",
            "action": command["action"],
            "timeout_ms": timeout_ms,
        }

    def stop_manual_jog(self) -> None:
        if self._jog is not None:
            self._jog.stop()
        self._last_jog_signature = None
        if self.system_state == "manual_jogging":
            self.system_state = "idle"

    def _on_jog_stopped(self, reason: str) -> None:
        """点动线程因看门狗/异常自行停止时同步状态，避免界面停在 jogging。"""
        with self._lock:
            self._last_jog_signature = None
            if self.system_state == "manual_jogging":
                self.system_state = "idle"

    def _stop_gripper_motion(self) -> None:
        if self._gripper_connected and self._gripper is not None:
            try:
                self._gripper.stop()
            except Exception:
                pass

    def wait_manual_motion(self, timeout_s: float = 30.0) -> Dict[str, Any]:
        """等待绝对关节运动结束（由后台 movej 线程写入完成结果）。"""
        pending = self._manual_move
        if pending is None:
            return {
                "success": True,
                "robot_result": "completed",
                "current_joints": list(self.current_joints),
            }

        if not pending["done"].wait(max(0.1, float(timeout_s))):
            # 超时按安全优先处理：停掉运动并返回失败。
            self._stop_manual_motion()
            return {
                "success": False,
                "robot_result": "failed",
                "code": "motion_timeout",
                "message": "manual motion completion timed out",
                "current_joints": list(self.current_joints),
            }
        return dict(pending.get("result") or {
            "success": False,
            "robot_result": "failed",
            "code": "motion_failed",
            "message": "manual motion finished without a result",
            "current_joints": list(self.current_joints),
        })

    # ------------------------------------------------------------------
    # system control
    # ------------------------------------------------------------------
    def control(self, command: str, parameters: Dict[str, Any]) -> Dict[str, Any]:
        if command == "set_mode":
            return self.set_mode(parameters.get("mode"))
        if command == "initialize":
            self._stop_manual_motion()
            result = self.initialize()
            health = result.get("health") or evaluate_health(
                {
                    "robot_arm": result["robot_ok"],
                    "camera": result["camera_ok"],
                    "gripper": result["gripper_ok"],
                }
            )
            accepted = bool(health["required_ok"])
            all_ok = all(
                result[key] for key in ("robot_ok", "gripper_ok", "camera_ok", "detector_ok")
            )
            self.system_state = "idle" if accepted else "fault"
            failed = ", ".join(health["failed"])
            return {
                "accepted": accepted,
                "command": command,
                "status": self.system_state,
                "mode": self.operation_mode,
                "code": "ok" if all_ok else "init_incomplete" if accepted else "init_failed",
                "message": (
                    "hardware initialized"
                    if all_ok
                    else f"required device unavailable: {failed}" if failed
                    else "hardware init incomplete; manual jog available"
                ),
                "devices": result,
                "parameters": parameters,
            }
        if command == "emergency_stop":
            self._stop_manual_motion()
            if self._sample_can is not None:
                self._sample_can.stop()
            self._stop_gripper_motion()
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
            self._stop_manual_motion()
            self._stop_gripper_motion()
            self.system_state = "idle"
            self.current_task_id = None
        elif command == "pause":
            self._stop_manual_motion()
            self._stop_gripper_motion()
            self.system_state = "paused"
        elif command == "resume":
            self.system_state = "running"
        elif command == "reset":
            self._stop_manual_motion()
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

    def shutdown(self) -> None:
        """Release all hardware resources; safe to call more than once."""
        self._stop_manual_motion()
        if self._sample_can is not None:
            try:
                self._sample_can.stop()
                self._sample_can.disconnect()
            except Exception:
                pass
            self._sample_can_connected = False
        if self._gripper is not None:
            try:
                self._gripper.disconnect()
            except Exception:
                pass
            self._gripper_connected = False
        if self._control_udp is not None:
            try:
                self._control_udp.disconnect()
            except Exception:
                pass
            self._control_udp_connected = False
            self._light_device = None
            self.light_state["online"] = False
        if self._robot_connected and self._robot is not None:
            try:
                self._robot.disconnect()
            except Exception:
                pass
            self._robot_connected = False
        if self._camera is not None:
            try:
                self._camera.stop()
            except Exception:
                pass
        self.system_state = "offline"

    # ------------------------------------------------------------------
    # config and light interfaces
    # ------------------------------------------------------------------
    def get_config(self) -> Dict[str, Any]:
        return self.module_config.all()

    def set_config(self, updates: Dict[str, Any]):
        return self.module_config.apply(updates)

    def gripper_control(self, action: Any) -> Dict[str, Any]:
        """手动模式下直接控制夹爪张开/闭合/停止（不依赖自动抓取任务）。"""
        error = validate_manual_motion_allowed(self.operation_mode, self.system_state)
        if error:
            return error
        if self.current_task_id is not None or self.system_state in ("manual_moving", "manual_jogging"):
            return {
                "accepted": False,
                "code": "motion_active",
                "mode": self.operation_mode,
                "message": "wait for the current motion to finish before operating the gripper",
            }
        command = str(action or "").strip().lower()
        if command not in ("open", "close", "stop"):
            return {
                "accepted": False,
                "code": "invalid_gripper_action",
                "mode": self.operation_mode,
                "message": "action must be one of: open, close, stop",
            }
        if not self._gripper_connected or self._gripper is None:
            if self._ensure_gripper():
                try:
                    self._gripper_connected = bool(self._gripper.connect())
                except Exception as exc:
                    self._device_errors["gripper"] = str(exc)
            if not self._gripper_connected:
                reason = self._device_errors.get(
                    "gripper", self._device_errors.get("control_udp", "gripper UDP channel unavailable")
                )
                return {
                    "accepted": False,
                    "code": "device_not_connected",
                    "mode": self.operation_mode,
                    "message": reason,
                }
        try:
            ok = bool(getattr(self._gripper, command)())
        except Exception as exc:
            return {
                "accepted": False,
                "code": "gripper_error",
                "mode": self.operation_mode,
                "message": str(exc),
            }
        if not ok:
            return {
                "accepted": False,
                "code": "gripper_failed",
                "mode": self.operation_mode,
                "message": f"gripper {command} command failed",
            }
        return {
            "accepted": True,
            "code": "ok",
            "mode": self.operation_mode,
            "action": command,
            "gripper_result": {"open": "opened", "close": "closed", "stop": "stopped"}[command],
        }

    def light_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        error, changes = validate_light_command(payload, supports_brightness=False)
        if error:
            return error

        if self._light_device is None:
            self._ensure_light()
        if self._light_device is not None:
            on = changes.get("on", self.light_state["on"])
            try:
                ok = self._light_device.set_light(on)
            except Exception as exc:
                return {"accepted": False, "code": "light_device_error", "message": str(exc)}
            if not ok:
                return {"accepted": False, "code": "light_device_error", "message": "light device rejected the command"}
            self.light_state.update({"online": True, "on": on})
        elif self._control_udp_configured():
            return {
                "accepted": False,
                "code": "light_device_error",
                "message": self._device_errors.get("control_udp", "manual control UDP unavailable"),
            }
        else:
            # 未配置手动控制链路时不接灯，仅回显请求状态，方便前端联调。
            self.light_state.update(changes)
            self.light_state.setdefault("on", False)
            self.light_state["brightness_supported"] = False
            self.light_state["brightness"] = None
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

        health = evaluate_health(
            {
                "robot_arm": self._robot_connected and "robot_arm" not in self._device_errors,
                "camera": self._camera is not None and "depth_camera" not in self._device_errors,
                "gripper": self._gripper_connected and "gripper" not in self._device_errors,
            }
        )
        # 整体状态按配置的必需设备清单推导：必需设备掉线时对外报告 fault，
        # 未列入清单的设备异常只体现在 device_errors 中。
        system_state = self.system_state
        if (
            health["required_devices"]
            and not health["required_ok"]
            and system_state not in ("offline", "emergency_stop")
        ):
            system_state = "fault"

        return {
            "system_state": system_state,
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
                    "width": CAMERA_CONFIG.get("width", 848),
                    "height": CAMERA_CONFIG.get("height", 480),
                    "fps": CAMERA_CONFIG.get("fps", 90),
                    "depth_fps": CAMERA_CONFIG.get("depth_fps", CAMERA_CONFIG.get("fps", 90)),
                    "color_fps": CAMERA_CONFIG.get("color_fps", CAMERA_CONFIG.get("fps", 90)),
                },
                "global_camera": {
                    "online": self._global_camera is not None,
                    "state": "ready" if self._global_camera is not None else "offline",
                },
                "light": {
                    "online": self.light_state["online"],
                    "state": "ready" if self.light_state["online"] else "offline",
                    "on": self.light_state["on"],
                    "brightness_supported": False,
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
                    "online": self._gripper_connected,
                    "state": "ready" if self._gripper_connected else "offline",
                    "fault": "gripper" in self._device_errors,
                    "feedback": (
                        self._gripper.get_feedback()
                        if self._gripper_connected and self._gripper is not None and hasattr(self._gripper, "get_feedback")
                        else None
                    ),
                },
                "sample_can": {
                    "online": self._sample_can_connected,
                    "state": "ready" if self._sample_can_connected else "offline",
                    "fault": "sample_can" in self._device_errors,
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
            "health": health,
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
