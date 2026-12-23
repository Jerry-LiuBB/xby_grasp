"""Eye-in-hand QR runtime; retains existing MQTT recognize/grasp topics."""
import copy
import logging
import math
import os
import sys
import threading
import time

import numpy as np

from communication.hardware_runtime import HardwareRecognitionRuntime
from communication.health import evaluate_health
from utils.qr_grasp import (DEFAULT_QR_CONFIG, camera_marker_in_base, load_config, plan_grasp,
                            read_robot_pose, sdk_pose_from_tcp, sdk_tcp_transform, validate_motion_config)
from utils.rigid_transform import inverse, pose_difference, pose_to_transform
from vision.qr_pose import QRPoseDetector

LOGGER = logging.getLogger(__name__)

# grasp_preview_app / auto_grasp live in scripts/, which is sys.path[0] only
# when launched via a script.  Make them importable from any entry point.
_SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")
if _SCRIPTS_DIR not in sys.path:
    sys.path.append(_SCRIPTS_DIR)


class QRRecognitionRuntime(HardwareRecognitionRuntime):
    asynchronous_tasks = True

    def __init__(self, config_path=None, qr_config=None, **kwargs):
        super().__init__(**kwargs)
        self.qr_config_path = config_path if config_path is not None else DEFAULT_QR_CONFIG
        self.qr_config = copy.deepcopy(qr_config) if qr_config is not None else load_config(self.qr_config_path)
        self._detector = QRPoseDetector(self.qr_config["cans"], self.qr_config.get("detector"))
        self._camera_ready = False
        self._task_lock = threading.Lock()
        self._cancel = threading.Event()
        self._abort_reason = None

    def _ensure_camera(self):
        if self._camera is None:
            from camera.realsense_camera import RealSenseCamera
            camera_config = self.qr_config.get("camera", {}) if isinstance(self.qr_config, dict) else {}
            color_size = tuple(camera_config.get("color_size", (1280, 720)))
            self._camera = RealSenseCamera(color_size=color_size)
        return True

    def initialize(self):
        errors = {}
        robot_ok = self._ensure_robot()
        if not robot_ok:
            errors["robot_arm"] = self._device_errors.get("robot_arm", "connection failed")
        try:
            camera_ok = self._ensure_camera()
            if camera_ok:
                if not self._camera_ready:
                    self._camera.init()
                self._camera.get_color_calibration()
                self._camera_ready = True
        except Exception as exc:
            camera_ok = False
            errors["depth_camera"] = str(exc)
        if not camera_ok:
            self._camera_ready = False
            errors.setdefault("depth_camera", "camera initialization failed")
            try:
                self._camera.stop()
            except Exception:
                pass
        try:
            gripper_ok = self._gripper_connected
            if not gripper_ok:
                gripper_ok = self._ensure_gripper() and bool(self._gripper.connect())
                self._gripper_connected = gripper_ok
        except Exception as exc:
            gripper_ok = False
            errors["gripper"] = str(exc)
        if not gripper_ok:
            errors.setdefault("gripper", self._device_errors.get("gripper", "gripper UDP channel not configured"))
        try:
            if not self._ensure_light():
                errors.setdefault("light", self._device_errors.get("light", "light UDP channel unavailable"))
        except Exception as exc:
            errors["light"] = str(exc)
        for device in ("robot_arm", "depth_camera", "gripper"):
            self._device_errors.pop(device, None)
        self._device_errors.update(errors)
        # Recognition is possible without an online gripper. Actual grasp has
        # additional mandatory calibration and motion checks.
        health = evaluate_health(
            {"robot_arm": robot_ok, "camera": camera_ok, "gripper": gripper_ok}
        )
        return {"robot_ok": robot_ok, "camera_ok": camera_ok, "detector_ok": True,
                "gripper_ok": gripper_ok, "health": health, "errors": errors}

    def _guard(self, started=None, deadline_ms=None):
        if self._cancel.is_set():
            raise ValueError(self._abort_reason or "task_cancelled")
        if self.operation_mode != "auto":
            raise ValueError("mode_mismatch")
        if self.system_state not in ("idle", "running"):
            raise ValueError("system_not_ready")
        if started is not None and self._deadline_exceeded(deadline_ms, started):
            self._interrupt("task_timeout")
            raise ValueError("task_timeout")

    def _interrupt(self, reason):
        self._abort_reason = reason
        self._cancel.set()
        if self._robot_connected:
            try:
                return bool(self._robot.stop_motion())
            except Exception:
                return False
        return True

    def control(self, command, parameters):
        if command == "initialize":
            if self.current_task_id:
                return {"accepted": False, "code": "task_busy"}
            result = self.initialize()
            health = result.get("health") or evaluate_health(
                {
                    "robot_arm": result["robot_ok"],
                    "camera": result["camera_ok"],
                    "gripper": result["gripper_ok"],
                }
            )
            accepted = bool(health["required_ok"])
            self.system_state = "idle" if accepted else "fault"
            if accepted:
                self._cancel.clear()
                self._abort_reason = None
            payload = {
                "accepted": accepted,
                "command": command,
                "code": "ok" if accepted else "init_failed",
                "devices": result,
            }
            if not accepted:
                payload["message"] = "required device unavailable: " + ", ".join(health["failed"])
            return payload
        if command in ("emergency_stop", "stop", "pause"):
            self.stop_manual_jog()
            if getattr(self, "_sample_can", None) is not None:
                self._sample_can.stop()
            if self._gripper_connected and self._gripper is not None:
                try:
                    self._gripper.stop()
                except Exception:
                    pass
            stopped = self._interrupt("emergency_stop" if command == "emergency_stop" else "task_cancelled")
            self.system_state = "emergency_stop" if command == "emergency_stop" else "idle"
            if not stopped:
                self.system_state = "fault"
            return {"accepted": stopped, "command": command, "code": "ok" if stopped else "stop_failed"}
        if self.current_task_id and command in ("reset", "start", "resume"):
            return {"accepted": False, "code": "task_busy", "message": "Wait for the interrupted task to exit"}
        if command in ("start", "resume") and (self.system_state == "emergency_stop" or self._cancel.is_set()):
            return {"accepted": False, "code": "reset_required"}
        if command == "reset":
            if self.system_state == "fault":
                return {"accepted": False, "code": "initialize_required"}
            self._cancel.clear()
            self._abort_reason = None
        return super().control(command, parameters)

    def task_control(self, request):
        if request.get("task_id") not in (None, self.current_task_id):
            return {"accepted": False, "code": "task_id_mismatch"}
        if request.get("command") in ("stop", "cancel", "pause"):
            response = self.control("stop", {})
            response.update({"task_id": self.current_task_id, "status": "cancelled",
                             "message": "Task aborted; restart from a fresh QR observation"})
            return response
        return {"accepted": False, "code": "unsupported_task_control",
                "message": "QR grasp does not resume interrupted trajectories; submit a new task after reset"}

    def set_mode(self, mode):
        if self.system_state == "fault":
            return {"accepted": False, "code": "initialize_required"}
        return super().set_mode(mode)

    def manual_joint_move(self, *args, **kwargs):
        if self.current_task_id:
            return {"accepted": False, "code": "task_busy"}
        if self._cancel.is_set() or self.system_state not in (
            "idle", "running", "manual_jogging", "manual_moving"
        ):
            return {"accepted": False, "code": "initialize_required" if self.system_state == "fault" else "reset_required"}
        return super().manual_joint_move(*args, **kwargs)

    def manual_jog(self, *args, **kwargs):
        if self.current_task_id:
            return {"accepted": False, "code": "task_busy"}
        if self._cancel.is_set() or self.system_state not in (
            "idle", "running", "manual_jogging", "manual_moving"
        ):
            return {"accepted": False, "code": "initialize_required" if self.system_state == "fault" else "reset_required"}
        return super().manual_jog(*args, **kwargs)

    def sample_can(self, *args, **kwargs):
        if self.current_task_id:
            return {"accepted": False, "code": "can_busy", "message": "a grasp task is active"}
        return super().sample_can(*args, **kwargs)

    def _observe(self, payload, started, deadline_ms, stable=False):
        motion = self.qr_config["motion"]
        calibration = self._camera.get_color_calibration()
        count = motion["stable_frame_count"] if stable else 1
        previous = None
        result = None
        valid = 0
        attempts = 0
        max_attempts = max(30, count * 10)
        last_error = None
        while valid < count and attempts < max_attempts:
            attempts += 1
            self._guard(started, deadline_ms)
            before = read_robot_pose(self._robot, self.qr_config)
            # Discard buffered frames after motion; all retained observations
            # are taken while the tool is stationary.
            for _ in range(3):
                color, depth, _ = self._camera.get_frames()
            after = read_robot_pose(self._robot, self.qr_config)
            delta, angle = pose_difference(pose_to_transform(before), pose_to_transform(after))
            if delta > 0.0005 or angle > 0.2:
                raise ValueError("robot_not_stationary")
            if color is None or depth is None:
                raise ValueError("camera_error")
            if color.shape[1] != calibration["width"] or color.shape[0] != calibration["height"] or depth.shape != color.shape[:2]:
                raise ValueError("camera_calibration_resolution_mismatch")
            base_rotation = None
            if self.qr_config.get("T_flange_camera") is not None:
                robot_frame = pose_to_transform(before)
                if self.qr_config["robot_pose_frame"] == "tcp":
                    robot_frame = robot_frame @ inverse(self.qr_config.get("T_flange_tcp"))
                base_rotation = (robot_frame @ np.asarray(self.qr_config["T_flange_camera"], float))[:3, :3]
            detections = self._detector.detect(color, calibration["camera_matrix"],
                                               calibration["distortion_coefficients"], depth,
                                               self._camera.get_depth_scale(),
                                               distortion_model=calibration.get("distortion_model"),
                                               base_rotation=base_rotation)
            try:
                candidate = self._detector.select(detections, payload)
            except ValueError as exc:
                if str(exc) == "qr_target_ambiguous":
                    raise
                # Single-frame ambiguity/quality failures are common for small
                # QR codes; try another frame while the robot is stationary.
                last_error = exc
                continue
            # Pin one payload for the entire task, including later frames.
            payload = candidate["payload"]
            candidate = dict(candidate, robot_pose=after)
            base_marker = camera_marker_in_base(self.qr_config, after, candidate["T_camera_marker"]) if stable else None
            if stable and previous is not None:
                delta, angle = pose_difference(previous, base_marker)
                if delta > motion["max_stability_translation_m"] or angle > motion["max_stability_rotation_deg"]:
                    last_error = ValueError("qr_pose_unstable")
                    previous = None
                    valid = 0
                    result = None
                    continue
            previous = base_marker
            valid += 1
            result = candidate
        if result is None or valid < count:
            raise last_error or ValueError("qr_target_not_found")
        return result

    def _move(self, pose, speed, started, deadline_ms):
        self._guard(started, deadline_ms)
        target = sdk_pose_from_tcp(self.qr_config, pose)
        before = self._robot.get_current_pose()
        distance, angle = pose_difference(pose_to_transform(before), pose_to_transform(target))
        motion = self.qr_config["motion"]
        if angle > motion["max_tcp_rotation_deg"]:
            raise ValueError("qr_motion_rotation_too_large")
        segments = max(1, int(math.ceil(distance / motion["max_tcp_step_m"])))
        start = list(before)
        for index in range(1, segments + 1):
            self._guard(started, deadline_ms)
            self._check_joint_limit()
            fraction = index / segments
            segment = list(pose)
            segment[:3] = [start[axis] + (pose[axis] - start[axis]) * fraction for axis in range(3)]
            predicted = getattr(self._robot, "predict_joint_angles", None)
            if predicted is None and motion.get("require_joint_2_prediction", False):
                raise ValueError("joint_2_prediction_unavailable")
            if predicted is not None:
                try:
                    joints = predicted(segment)
                except (NotImplementedError, AttributeError):
                    joints = None
                if joints is None and motion.get("require_joint_2_prediction", False):
                    raise ValueError("joint_2_prediction_unavailable")
                self._check_joint_limit(joints)
            if not self._robot.movel(segment, v=speed, r=0, block=1):
                raise ValueError("robot_motion_failed")
            self._guard(started, deadline_ms)
            actual = self._robot.get_current_pose()
            distance, angle = pose_difference(pose_to_transform(actual), pose_to_transform(segment))
            if distance > 0.003 or angle > 3:
                raise ValueError("robot_target_not_reached")
            self._check_joint_limit()
            start = list(actual)

    def _check_joint_limit(self, joints=None):
        limit = float(self.qr_config["motion"].get("joint_2_max_deg", 95.0))
        margin = float(self.qr_config["motion"].get("joint_limit_margin_deg", 1.0))
        index = int(self.qr_config["motion"].get("joint_2_index", 1))
        if joints is None:
            getter = getattr(self._robot, "get_current_joint", None)
            if getter is None:
                return
            joints = getter()
        if joints is None or len(joints) <= index:
            return
        value = float(joints[index])
        if abs(value) > limit - margin:
            raise ValueError(f"joint_2_limit_exceeded: {value:.2f} deg, limit ±{limit:.2f} deg")

    def _execute(self, request, execute_grasp):
        started = time.monotonic()
        task_id = request.get("task_id", f"qr-{time.time_ns()}")
        task_type = request.get("task_type", "grasp" if execute_grasp else "recognize")
        if not self._task_lock.acquire(blocking=False):
            return self._task_failed(task_id, task_type, started, "task_busy", "Another QR task is active")
        timer = None
        try:
            # A previous task's watchdog timeout leaves the cancellation event
            # set, and by then the SDK-side watchdog has already drained
            # (timer.join() waited for it).  Clear that stale timeout here so
            # one slow task cannot poison every later task; external stops
            # (emergency_stop / task_cancelled) still require an explicit
            # reset through control("reset").
            if self._cancel.is_set() and self._abort_reason == "task_timeout":
                self._cancel.clear()
                self._abort_reason = None
            self._guard()
            if not self._camera_ready or not self._robot_connected:
                raise ValueError("not_initialized")
            if execute_grasp:
                validate_motion_config(self.qr_config)
                if not self._gripper_connected:
                    raise ValueError("gripper_not_initialized")
            deadline_ms = self._deadline_ms(request)
            if deadline_ms is None or not math.isfinite(deadline_ms):
                raise ValueError("positive_timeout_required")
            self.current_task_id = task_id
            self.system_state = "running"
            if execute_grasp:
                remaining = max(0, deadline_ms / 1000 - (time.monotonic() - started))
                timer = threading.Timer(remaining, self._interrupt, args=("task_timeout",))
                timer.daemon = True
                timer.start()
            payload = request.get("target_id")
            detection = self._observe(payload, started, deadline_ms, stable=execute_grasp)
            plan = None
            if execute_grasp:
                plan = plan_grasp(self.qr_config, detection, detection["robot_pose"])
                self._guard(started, deadline_ms)
                self._check_joint_limit()
                if not self._gripper.open():
                    raise ValueError("gripper_open_failed")
                motion = self.qr_config["motion"]
                self._move(plan["pre_grasp_pose"], motion["move_speed_percent"], started, deadline_ms)
                if self._cancel.wait(motion["settle_seconds"]):
                    self._guard(started, deadline_ms)
                second = self._observe(detection["payload"], started, deadline_ms, stable=True)
                corrected = plan_grasp(self.qr_config, second, second["robot_pose"])
                delta, angle = pose_difference(pose_to_transform(plan["grasp_pose"]), pose_to_transform(corrected["grasp_pose"]))
                if delta > motion["max_relocalization_translation_m"] or angle > motion["max_relocalization_rotation_deg"]:
                    raise ValueError("qr_relocalization_mismatch")
                # Reach the corrected approach before the final approach. For
                # side holes the finger pins enter through gripper closing.
                self._move(corrected["pre_grasp_pose"], motion["grasp_speed_percent"], started, deadline_ms)
                self._move(corrected["grasp_pose"], motion["grasp_speed_percent"], started, deadline_ms)
                self._guard(started, deadline_ms)
                if not self._gripper.close():
                    raise ValueError("gripper_close_failed")
                self._move(corrected["lift_pose"], motion["grasp_speed_percent"], started, deadline_ms)
                plan = corrected
            location = {"coordinate_frame": "camera_color", "pose_source": "qr",
                        "T_camera_marker": detection["T_camera_marker"], "calibrated": False}
            if self.qr_config.get("T_flange_camera") is not None and self.qr_config.get("T_flange_tcp") is not None:
                base_marker = camera_marker_in_base(self.qr_config, detection["robot_pose"], detection["T_camera_marker"])
                location = {"coordinate_frame": "robot_base", "pose_source": "qr",
                            "T_base_marker": base_marker.tolist(), "calibrated": True}
            self._guard(started, deadline_ms)
            result = {"task_id": task_id, "task_type": task_type, "status": "completed", "success": True,
                      "duration_ms": int((time.monotonic()-started)*1000), "failure_reason": None,
                      "recognition_result": {"detected": True, "target_count": 1, "targets": [detection]},
                      "location_result": location, "grasp_plan": plan}
            if execute_grasp:
                result["grasp_result"] = {"target_id": detection["payload"], "robot_result": "completed",
                                          "gripper_result": "close_command_acknowledged", "grasp_verified": None}
                result["grasp_execution_result"] = {"second_detection_used": True, "retry_count": 0,
                                                    "lift_result": "completed", "grasp_verified": None}
            return result
        except Exception as exc:
            reason = str(exc)
            if execute_grasp and self.current_task_id:
                stopped = self._interrupt(reason)
                if not stopped:
                    self.system_state = "fault"
            return self._task_failed(task_id, task_type, started, reason, reason)
        finally:
            if timer is not None:
                timer.cancel()
                # A watchdog already inside the SDK must finish before another
                # task can acquire this lock and reset its cancellation state.
                timer.join()
            self.current_task_id = None
            if self.system_state == "running":
                self.system_state = "idle"
            self._task_lock.release()

    def recognize(self, request):
        return self._execute(request, False)

    def grasp(self, request):
        return self._execute(request, True)

    def status(self):
        status = super().status()
        camera = status["devices"]["depth_camera"]
        camera.update(online=self._camera_ready, state="ready" if self._camera_ready else "offline")
        if self._camera_ready:
            calibration = self._camera.get_color_calibration()
            camera.update(color_width=calibration["width"], color_height=calibration["height"])
        status["algorithms"]["recognition"] = {"state": "ready", "model": "qr_code", "requires_training": False}
        status["algorithms"]["localization"] = {"state": "configured" if self.qr_config.get("T_flange_camera") else "uncalibrated"}
        status["algorithms"]["fusion"] = {"state": "not_used", "sources": ["color_camera", "aligned_depth"]}
        status["capabilities"]["automatic_grasp"] = self.qr_config["motion"].get("enabled") is True
        status["qr_calibration_version"] = self.qr_config["calibration_version"]
        status["qr_profiles"] = {payload: {"size_verified": can.get("size_verified") is True,
                                           "calibrated": can.get("calibrated") is True}
                                 for payload, can in self.qr_config["cans"].items()}
        return status


class _PreviewObserver:
    """Raw QR recognition view handed to grasp_preview_app.

    grasp_preview_app calls ``runtime.recognize(...)`` internally to take
    frames.  Routing that call through the outer MQTT task entry would recurse
    into the preview pipeline and hit its task lock, so the preview task uses
    this observer which only performs single-shot QR observation.
    """

    def __init__(self, runtime):
        self._runtime = runtime
        self._camera = runtime._camera

    def recognize(self, request):
        return self._runtime._recognize_raw(request)


class QRPreviewRuntime(QRRecognitionRuntime):
    """MQTT QR runtime using the operator-verified grasp_preview_app pipeline.

    recognize/grasp tasks run ``grasp_preview_app.run_once`` exactly as the
    interactive preview does: multi-frame median QR recognition, the fixed
    operator-given grasp geometry (solve_target), seeded IK search, joint-walk
    to hover and 10 mm straight-line entry (line_move).  After a successful
    grasp the gripper is closed if the UDP gripper channel is connected.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._apply_preview_tuning()

    def _apply_preview_tuning(self):
        import auto_grasp as ag

        ag.apply_tuning(self.qr_config)
        ag.RECOGNIZE_TIMEOUT_MS = max(int(ag.RECOGNIZE_TIMEOUT_MS), 30000)

    def _recognize_raw(self, request):
        """Single recognition pass without touching task state or the task lock."""
        started = time.monotonic()
        task_id = request.get("task_id", f"qr-{time.time_ns()}")
        task_type = request.get("task_type", "recognize")
        try:
            self._guard()
            if not self._camera_ready or not self._robot_connected:
                raise ValueError("not_initialized")
            deadline_ms = self._deadline_ms(request)
            if deadline_ms is None or not math.isfinite(deadline_ms):
                raise ValueError("positive_timeout_required")
            detection = self._observe(request.get("target_id"), started, deadline_ms, stable=False)
            location = {"coordinate_frame": "camera_color", "pose_source": "qr",
                        "T_camera_marker": detection["T_camera_marker"], "calibrated": False}
            if self.qr_config.get("T_flange_camera") is not None and self.qr_config.get("T_flange_tcp") is not None:
                base_marker = camera_marker_in_base(self.qr_config, detection["robot_pose"],
                                                    detection["T_camera_marker"])
                location = {"coordinate_frame": "robot_base", "pose_source": "qr",
                            "T_base_marker": base_marker.tolist(), "calibrated": True}
            return {"task_id": task_id, "task_type": task_type, "status": "completed", "success": True,
                    "duration_ms": int((time.monotonic() - started) * 1000), "failure_reason": None,
                    "recognition_result": {"detected": True, "target_count": 1, "targets": [detection]},
                    "location_result": location}
        except Exception as exc:
            reason = str(exc)
            return self._task_failed(task_id, task_type, started, reason, reason)

    def recognize(self, request):
        return self._run_preview(request, False)

    def grasp(self, request):
        return self._run_preview(request, True)

    def _run_preview(self, request, do_grasp):
        import auto_grasp as ag
        import grasp_preview_app as gp

        started = time.monotonic()
        task_id = request.get("task_id", f"qr-{time.time_ns()}")
        task_type = request.get("task_type", "grasp" if do_grasp else "recognize")
        log_enabled = bool(do_grasp and request.get("task_type") != "recognize")
        lines = []
        log_entries = []

        def stamp(message):
            return f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {message}"

        def log(message):
            text = str(message)
            lines.append(text)
            log_entries.append(stamp(text))
            LOGGER.info("[grasp_preview] %s", text)

        header = {
            "source": "mqtt_qr_preview",
            "task_type": task_type,
            "target_id": request.get("target_id") or ag.TARGET_ID,
            "config": os.path.abspath(self.qr_config_path),
            "calibration_version": self.qr_config.get("calibration_version"),
        }

        def finish(result):
            if log_enabled:
                gp.save_grasp_log(task_id, log_entries, header=header, result=result)
            return result

        if not self._task_lock.acquire(blocking=False):
            log_entries.append(stamp("Another QR task is active"))
            return finish(self._task_failed(task_id, task_type, started, "task_busy", "Another QR task is active"))

        previous_target = ag.TARGET_ID
        try:
            self._guard()
            if not self._camera_ready or not self._robot_connected:
                raise ValueError("not_initialized")
            requested_target = request.get("target_id")
            if requested_target is not None:
                if requested_target not in self.qr_config["cans"]:
                    raise ValueError(f"unknown_target_id: {requested_target}")
                ag.TARGET_ID = requested_target
            header["target_id"] = ag.TARGET_ID
            do_grasp = bool(do_grasp and request.get("task_type") != "recognize")
            try:
                sdk_tcp_transform(self.qr_config)
            except ValueError as exc:
                return finish(self._task_failed(
                    task_id, task_type, started, "invalid_tool_frame",
                    f"{os.path.abspath(self.qr_config_path)} — {exc}",
                ))
            self.current_task_id = task_id
            self.system_state = "running"
            # grasp_preview_app.annotate() projects onto the snapshot frame using
            # these cached intrinsics; the interactive app loads them in main().
            gp.load_calibration(self)

            if do_grasp:
                if not self._gripper_connected:
                    if self._ensure_gripper():
                        try:
                            self._gripper_connected = bool(self._gripper.connect())
                        except Exception as exc:
                            log(f"gripper reconnect failed: {exc}")
                    if not self._gripper_connected:
                        reason = self._device_errors.get(
                            "gripper", self._device_errors.get("control_udp", "gripper not connected")
                        )
                        return finish(self._task_failed(
                            task_id, task_type, started, "gripper_not_initialized",
                            f"gripper UDP channel unavailable: {reason}",
                        ))
                try:
                    if not self._gripper.open():
                        feedback = None
                        try:
                            feedback = self._gripper.get_feedback()
                        except Exception:
                            pass
                        detail = f"gripper open command failed (feedback={feedback})"
                        log(detail)
                        return finish(self._task_failed(
                            task_id, task_type, started, "gripper_open_failed", detail,
                        ))
                except Exception as exc:
                    log(f"gripper open failed: {exc}")
                    return finish(self._task_failed(task_id, task_type, started, "gripper_open_failed", str(exc)))

            ok = bool(gp.run_once(_PreviewObserver(self), self._robot, self.qr_config, do_grasp, log))
            closed = False
            if do_grasp and ok:
                if self._gripper_connected:
                    try:
                        closed = bool(self._gripper.close())
                        if not closed:
                            log("gripper close returned false")
                    except Exception as exc:
                        log(f"gripper close failed: {exc}")
                        closed = False
                else:
                    log("gripper not connected; skip close")
            if not ok:
                detail = "; ".join(lines[-3:]) if lines else "pipeline aborted"
                return finish(self._task_failed(task_id, task_type, started, "qr_task_failed", detail))
            return finish({
                "task_id": task_id,
                "task_type": task_type,
                "status": "completed",
                "success": True,
                "duration_ms": int((time.monotonic() - started) * 1000),
                "failure_reason": None,
                "recognition_result": {"detected": True, "pipeline": "grasp_preview_app"},
                "grasp_result": {
                    "robot_result": "completed",
                    "gripper_result": "closed" if closed else "not_closed",
                },
            })
        except Exception as exc:
            reason = str(exc)
            log_entries.append(stamp(f"exception: {reason}"))
            if do_grasp and self.current_task_id:
                try:
                    self._interrupt(reason)
                except Exception:
                    pass
            return finish(self._task_failed(task_id, task_type, started, reason, reason))
        finally:
            ag.TARGET_ID = previous_target
            self.current_task_id = None
            if self.system_state == "running":
                self.system_state = "idle"
            self._task_lock.release()
