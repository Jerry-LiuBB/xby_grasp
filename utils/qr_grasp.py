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


def read_robot_pose(robot, config):
    """The RealMan SDK reports active TCP poses; convert if config uses flange."""
    pose = robot.get_current_pose()
    if pose is None:
        raise ValueError("robot_pose_unavailable")
    matrix = pose_to_transform(pose)
    if config["robot_pose_frame"] == "flange":
        matrix = matrix @ inverse(config.get("T_flange_tcp"))
    return transform_to_pose(matrix)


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


def set_marker_size(config, payload, symbol_size_mm):
    """A changed metric scale invalidates all dependent hand-eye calibration."""
    if not np.isfinite(symbol_size_mm) or not 0 < symbol_size_mm <= 30:
        raise ValueError("Measured symbol size must be positive and fit the 30 mm label area")
    can = config["cans"][payload]
    changed = not np.isclose(can["marker_size_m"], symbol_size_mm / 1000, rtol=0, atol=1e-8)
    if changed and config.get("T_flange_camera") is not None:
        config["T_flange_camera"] = None
        for profile in config["cans"].values():
            profile["calibrated"] = False
            profile["T_marker_tcp"] = None
    can["marker_size_m"] = symbol_size_mm / 1000
    can["size_verified"], can["calibrated"], can["T_marker_tcp"] = True, False, None
    config["motion"]["enabled"] = False


def workspace_bounds(config):
    motion = config["motion"]
    lower = vector(motion.get("workspace_min_m"), "workspace_min_m")
    upper = vector(motion.get("workspace_max_m"), "workspace_max_m")
    if np.any(lower >= upper):
        raise ValueError("Invalid robot workspace bounds")
    return lower, upper


def validate_motion_config(config):
    motion = config["motion"]
    if motion.get("enabled") is not True:
        raise ValueError("qr_motion_disabled")
    if not config.get("calibration_version") or config["calibration_version"] == "unconfigured":
        raise ValueError("qr_calibration_missing")
    transform(config.get("T_flange_camera"), "T_flange_camera")
    transform(config.get("T_flange_tcp"), "T_flange_tcp")
    workspace_bounds(config)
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
    target = base_marker @ transform(can.get("T_marker_tcp"), "T_marker_tcp")
    approach = target.copy()
    approach[:3, 3] += target[:3, :3] @ vector(can.get("approach_offset_tcp_m"), "approach_offset_tcp_m")
    if np.linalg.norm(approach[:3, 3] - target[:3, 3]) < 0.005:
        raise ValueError("Pre-grasp offset must be at least 5 mm")
    lift = target.copy()
    lift[:3, 3] += vector(can.get("lift_offset_base_m"), "lift_offset_base_m")
    motion = config["motion"]
    lower, upper = workspace_bounds(config)
    for pose in (approach, target, lift):
        if np.any(pose[:3, 3] < lower) or np.any(pose[:3, 3] > upper):
            raise ValueError("qr_pose_outside_workspace")
    return {"payload": payload, "can_type": can["can_type"], "pose_source": "qr_rigid_calibration",
            "coordinate_frame": "robot_base", "pose_frame": "tool_tcp",
            "calibration_version": config["calibration_version"], "T_base_marker": base_marker.tolist(),
            "grasp_pose": transform_to_pose(target), "pre_grasp_pose": transform_to_pose(approach),
            "lift_pose": transform_to_pose(lift)}
