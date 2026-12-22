"""Per-can QR to tool calibration and eye-in-hand grasp planning."""
import json
from pathlib import Path

import numpy as np

from utils.rigid_transform import inverse, pose_to_transform, transform, transform_to_pose, vector


DEFAULT_QR_CONFIG = Path(__file__).resolve().parents[1] / "config" / "qr_grasp.example.json"


def load_config(path=DEFAULT_QR_CONFIG):
    with open(path, encoding="utf-8") as source:
        config = json.load(source)
    if config.get("schema_version") != 1 or config.get("robot_pose_frame") not in ("tcp", "flange"):
        raise ValueError("Unsupported QR config schema or robot_pose_frame")
    cans = config.get("cans")
    if not isinstance(cans, dict) or not cans:
        raise ValueError("Configure at least one QR payload")
    for payload, can in cans.items():
        if not payload or not can.get("can_type") or not np.isfinite(can.get("marker_size_m", 0)) or can["marker_size_m"] <= 0:
            raise ValueError(f"Invalid can profile: {payload}")
    return config


def save_config(path, config):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    # Existing real calibration files get a backup before replacement.
    if path.exists():
        from datetime import datetime
        backup = path.with_name(path.name + "." + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".bak")
        backup.write_bytes(path.read_bytes())
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)


def camera_marker_in_base(config, robot_pose, camera_marker):
    robot = pose_to_transform(robot_pose)
    if config["robot_pose_frame"] == "tcp":
        robot = robot @ inverse(config.get("T_flange_tcp"))
    return robot @ transform(config.get("T_flange_camera"), "T_flange_camera") @ transform(camera_marker, "T_camera_marker")


def sdk_tcp_transform(config):
    """Tool frame currently active in the controller.

    The RealMan SDK reports the active tool pose.  The factory ``Arm_Tip``
    tool is the flange itself (identity).  Older configs assumed the active
    tool was already the gripper TCP, so default to ``T_flange_tcp`` when the
    field is absent.
    """
    field = "T_sdk_tcp"
    if config.get(field) is None:
        field = "T_flange_tcp"
        if config.get(field) is None:
            raise ValueError("T_sdk_tcp 未配置，旧配置的备用字段 T_flange_tcp 也为空")
    try:
        return transform(config[field], field)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{field} 应为 4 行 4 列的有限数值刚体变换矩阵（平移单位为米）") from exc


def read_robot_pose(robot, config):
    """Return the robot pose in the frame requested by ``robot_pose_frame``."""
    pose = robot.get_current_pose()
    if pose is None:
        raise ValueError("robot_pose_unavailable")
    flange = pose_to_transform(pose) @ inverse(sdk_tcp_transform(config))
    if config["robot_pose_frame"] == "flange":
        return transform_to_pose(flange)
    return transform_to_pose(flange @ transform(config.get("T_flange_tcp"), "T_flange_tcp"))


def sdk_pose_from_tcp(config, tcp_pose):
    """Convert a planned gripper-TCP pose to the controller's active tool pose."""
    target = pose_to_transform(tcp_pose)
    target = target @ inverse(transform(config.get("T_flange_tcp"), "T_flange_tcp"))
    return transform_to_pose(target @ sdk_tcp_transform(config))


def tcp_pose_from_sdk(config, sdk_pose):
    """Convert the controller's active tool pose to the gripper-TCP pose."""
    target = pose_to_transform(sdk_pose) @ inverse(sdk_tcp_transform(config))
    return transform_to_pose(target @ transform(config.get("T_flange_tcp"), "T_flange_tcp"))


def validate_observation(config, payload, observation):
    can = config["cans"][payload]
    if not can.get("size_verified"):
        raise ValueError("Verify and measure the printed QR symbol size before teaching")
    if observation.get("robot_pose_frame") != config["robot_pose_frame"]:
        raise ValueError("Observation robot pose frame does not match config")
    detection = observation["detection"]
    if detection["payload"] != payload or not detection.get("pose_valid"):
        raise ValueError("Observation must contain this QR payload and a valid pose")
    if not np.isclose(observation.get("marker_size_m", -1), can["marker_size_m"], atol=1e-8, rtol=0):
        raise ValueError("Observation QR size differs from current measured size; recapture")
    pose_to_transform(observation.get("robot_pose"))
    transform(detection.get("T_camera_marker"), "T_camera_marker")


def teach_marker_tcp(config, payload, observation, target_tcp_pose):
    validate_observation(config, payload, observation)
    detection = observation["detection"]
    base_marker = camera_marker_in_base(config, observation["robot_pose"], detection["T_camera_marker"])
    return inverse(base_marker) @ pose_to_transform(target_tcp_pose)


def teach_center_tcp(config, payload, observation, target_tcp_pose):
    """Teach TCP relative to the configured grasp center on the QR marker."""
    validate_observation(config, payload, observation)
    detection = observation["detection"]
    base_marker = camera_marker_in_base(config, observation["robot_pose"], detection["T_camera_marker"])
    center_marker = base_marker @ _translation(config["cans"][payload].get(
        "grasp_center_offset_marker_m", [-0.05, 0.0, 0.0]))
    return inverse(center_marker) @ pose_to_transform(target_tcp_pose)


def set_marker_size(config, payload, symbol_size_mm):
    """A changed metric scale invalidates all dependent hand-eye calibration."""
    if not np.isfinite(symbol_size_mm) or not 0 < symbol_size_mm <= 30:
        raise ValueError("Measured symbol size must be positive and fit the 30 mm label area")
    can = config["cans"][payload]
    changed = not np.isclose(can["marker_size_m"], symbol_size_mm / 1000, rtol=0, atol=1e-8)
    if changed:
        if config.get("T_flange_camera") is not None:
            config["T_flange_camera"] = None
        for profile in config["cans"].values():
            profile["calibrated"] = False
            profile["T_marker_tcp"] = None
            profile["T_center_tcp"] = None
    can["marker_size_m"] = symbol_size_mm / 1000
    can["size_verified"], can["calibrated"] = True, False
    can["T_marker_tcp"] = None
    can["T_center_tcp"] = None
    config["motion"]["enabled"] = False


def workspace_bounds(config):
    motion = config["motion"]
    lower = vector(motion.get("workspace_min_m"), "workspace_min_m")
    upper = vector(motion.get("workspace_max_m"), "workspace_max_m")
    if np.any(lower >= upper):
        raise ValueError("Invalid robot workspace bounds")
    return lower, upper


def _translation(value):
    matrix = np.eye(4)
    matrix[:3, 3] = vector(value, "translation")
    return matrix


def _gripper_config(config):
    gripper = config.get("gripper", {})
    open_length = float(gripper.get("open_length_m", 0.30))
    closed_length = float(gripper.get("closed_length_m", 0.25))
    clearance = float(gripper.get("approach_clearance_m", 0.02))
    if not all(np.isfinite(value) and value > 0 for value in (open_length, closed_length, clearance)):
        raise ValueError("Gripper lengths and approach clearance must be positive")
    if closed_length > open_length:
        raise ValueError("Gripper closed length cannot exceed open length")
    return {"open_length_m": open_length, "closed_length_m": closed_length,
            "approach_clearance_m": clearance}


def _joint_limit_config(config):
    motion = config["motion"]
    maximum = float(motion.get("joint_2_max_deg", 95.0))
    margin = float(motion.get("joint_limit_margin_deg", 1.0))
    if not np.isfinite(maximum) or not 0 < maximum <= 180:
        raise ValueError("joint_2_max_deg must be between 0 and 180 degrees")
    if not np.isfinite(margin) or not 0 <= margin < maximum:
        raise ValueError("joint_limit_margin_deg is invalid")
    return {"joint_index": int(motion.get("joint_2_index", 1)),
            "max_deg": maximum, "margin_deg": margin}


def validate_motion_config(config):
    motion = config["motion"]
    if motion.get("enabled") is not True:
        raise ValueError("qr_motion_disabled")
    if not config.get("calibration_version") or config["calibration_version"] == "unconfigured":
        raise ValueError("qr_calibration_missing")
    transform(config.get("T_flange_camera"), "T_flange_camera")
    transform(config.get("T_flange_tcp"), "T_flange_tcp")
    workspace_bounds(config)
    _gripper_config(config)
    _joint_limit_config(config)
    for key in ("move_speed_percent", "grasp_speed_percent"):
        value = motion[key]
        if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 20:
            raise ValueError(f"{key} must be an integer from 1 to 20")
    for key in ("max_tcp_step_m", "max_tcp_rotation_deg", "max_stability_translation_m",
                "max_stability_rotation_deg", "max_relocalization_translation_m", "max_relocalization_rotation_deg"):
        if not np.isfinite(motion[key]) or motion[key] <= 0:
            raise ValueError(f"Invalid {key}")
    if not isinstance(motion["stable_frame_count"], int) or not 2 <= motion["stable_frame_count"] <= 20:
        raise ValueError("stable_frame_count must be between 2 and 20")
    if not np.isfinite(motion["settle_seconds"]) or not 0 <= motion["settle_seconds"] <= 10:
        raise ValueError("Invalid settle_seconds")


def plan_grasp(config, detection, robot_pose):
    payload = detection["payload"]
    can = config["cans"][payload]
    if not detection.get("pose_valid"):
        raise ValueError("qr_pose_invalid")
    if can.get("calibrated") is not True or can.get("size_verified") is not True:
        raise ValueError("qr_can_not_calibrated")
    base_marker = camera_marker_in_base(config, robot_pose, detection["T_camera_marker"])
    center_offset = can.get("grasp_center_offset_marker_m", [-0.05, 0.0, 0.0])
    center_marker = base_marker @ _translation(center_offset)
    center_tcp = can.get("T_center_tcp")
    if center_tcp is not None:
        target = center_marker @ transform(center_tcp, "T_center_tcp")
    else:
        # Preserve configurations created before the explicit center offset.
        target = base_marker @ transform(can.get("T_marker_tcp"), "T_marker_tcp")
    approach = target.copy()
    approach_offset_marker = can.get("approach_offset_marker_m")
    if approach_offset_marker is None:
        if can.get("approach_offset_tcp_m") is not None:
            approach_offset_marker = [0.0, 0.0, -0.05]
        else:
            gripper = _gripper_config(config)
            approach_offset_marker = [0.0, 0.0,
                                      -(gripper["open_length_m"] + gripper["approach_clearance_m"])]
    approach[:3, 3] += base_marker[:3, :3] @ vector(approach_offset_marker, "approach_offset_marker_m")
    if can.get("approach_offset_marker_m") is None and can.get("approach_offset_tcp_m") is not None:
        approach = target.copy()
        approach[:3, 3] += target[:3, :3] @ vector(can["approach_offset_tcp_m"], "approach_offset_tcp_m")
    if np.linalg.norm(approach[:3, 3] - target[:3, 3]) < 0.005:
        raise ValueError("Pre-grasp offset must be at least 5 mm")
    lift = target.copy()
    lift[:3, 3] += vector(can.get("lift_offset_base_m"), "lift_offset_base_m")
    motion = config["motion"]
    lower, upper = workspace_bounds(config)
    for pose in (approach, target, lift):
        if np.any(pose[:3, 3] < lower) or np.any(pose[:3, 3] > upper):
            raise ValueError("qr_pose_outside_workspace")
    gripper = _gripper_config(config)
    joint_limits = _joint_limit_config(config)
    approach_vector_marker = inverse(base_marker)[:3, :3] @ (approach[:3, 3] - target[:3, 3])
    if abs(approach_vector_marker[0]) > 1e-5 or abs(approach_vector_marker[1]) > 1e-5 or approach_vector_marker[2] >= 0:
        raise ValueError("Pre-grasp path must approach along the negative QR Z axis")
    return {"payload": payload, "can_type": can["can_type"], "pose_source": "qr_rigid_calibration",
            "coordinate_frame": "robot_base", "pose_frame": "tool_tcp",
            "calibration_version": config["calibration_version"], "T_base_marker": base_marker.tolist(),
            "grasp_center_offset_marker_m": vector(center_offset, "grasp_center_offset_marker_m").tolist(),
            "gripper": gripper, "joint_2_limit_deg": joint_limits["max_deg"],
            "approach_direction": "negative_qr_z_to_target",
            "grasp_pose": transform_to_pose(target), "pre_grasp_pose": transform_to_pose(approach),
            "lift_pose": transform_to_pose(lift)}
