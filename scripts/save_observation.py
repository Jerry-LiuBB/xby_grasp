"""Capture one stationary QR observation for later grasp-pose teaching."""

import argparse
import json
import os
import sys
from datetime import datetime, timezone

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from camera.realsense_camera import RealSenseCamera
from robot.realman_robot import RealManRobot
from utils.qr_grasp import load_config, read_robot_pose, tcp_pose_from_sdk
from utils.rigid_transform import inverse, pose_difference, pose_to_transform
from vision.qr_pose import QRPoseDetector


def main():
    parser = argparse.ArgumentParser(description="Save a QR observation at the current stationary pose")
    parser.add_argument("--qr-config", required=True)
    parser.add_argument("--target-id", default="CAN_A")
    parser.add_argument("--output-root", default=os.path.join(ROOT, "dataset", "qr_observations"))
    args = parser.parse_args()

    config = load_config(args.qr_config)
    camera_cfg = config.get("camera", {})
    color_size = tuple(camera_cfg.get("color_size", (1920, 1080)))
    detector = QRPoseDetector(config["cans"], config.get("detector"))
    camera = RealSenseCamera(color_size=color_size)
    robot = RealManRobot()

    if not robot.connect():
        raise SystemExit("robot connection failed")
    if not camera.init():
        robot.disconnect()
        raise SystemExit("camera init failed")

    try:
        calibration = camera.get_color_calibration()
        for _ in range(6):
            camera.get_frames()
        before = read_robot_pose(robot, config)
        color = depth = None
        for _ in range(3):
            color, depth, _ = camera.get_frames()
        after = read_robot_pose(robot, config)
        delta, angle = pose_difference(pose_to_transform(before), pose_to_transform(after))
        if delta > 0.0005 or angle > 0.2:
            raise SystemExit(f"robot_not_stationary: {delta * 1000:.2f}mm/{angle:.2f}deg")
        if color is None or depth is None:
            raise SystemExit("camera_error")
        if color.shape[1] != calibration["width"] or color.shape[0] != calibration["height"]:
            raise SystemExit("camera_calibration_resolution_mismatch")

        base_rotation = None
        if config.get("T_flange_camera") is not None:
            robot_frame = pose_to_transform(after)
            if config["robot_pose_frame"] == "tcp":
                robot_frame = robot_frame @ inverse(config.get("T_flange_tcp"))
            base_rotation = (robot_frame @ np.asarray(config["T_flange_camera"], float))[:3, :3]
        detections = detector.detect(
            color, calibration["camera_matrix"], calibration["distortion_coefficients"],
            depth, camera.get_depth_scale(), distortion_model=calibration.get("distortion_model"),
            base_rotation=base_rotation,
        )
        selected = detector.select(detections, args.target_id)

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        output = os.path.join(args.output_root, stamp)
        os.makedirs(output, exist_ok=True)
        observation = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "detection": selected,
            "robot_pose": after,
            "robot_pose_frame": config["robot_pose_frame"],
            "marker_size_m": config["cans"][selected["payload"]]["marker_size_m"],
            "color_calibration": calibration,
            "depth_scale": camera.get_depth_scale(),
        }
        cv2.imwrite(os.path.join(output, "color.jpg"), color)
        cv2.imwrite(os.path.join(output, "depth.png"), depth)
        with open(os.path.join(output, "observation.json"), "w", encoding="utf-8") as handle:
            json.dump(observation, handle, ensure_ascii=False, indent=2)

        raw_sdk = robot.get_current_pose()
        poses = {
            "raw_sdk_pose": raw_sdk,
            "flange_pose": after,
            "gripper_tcp_pose": tcp_pose_from_sdk(config, raw_sdk),
            "joint_deg": robot.get_current_joint(),
            "unit": "m_rad",
            "timestamp": datetime.now(timezone.utc).isoformat(),
        }
        with open(os.path.join(output, "recognition_pose.json"), "w", encoding="utf-8") as handle:
            json.dump(poses, handle, ensure_ascii=False, indent=2)

        print("OBSERVATION", os.path.join(output, "observation.json"))
        print("RECOGNITION_POSE", os.path.join(output, "recognition_pose.json"))
        print(json.dumps(poses, ensure_ascii=False, indent=2))
        print(json.dumps(selected, ensure_ascii=False, indent=2, default=str))
        return 0
    except Exception as exc:
        print("capture failed:", exc)
        return 1
    finally:
        try:
            camera.stop()
        except Exception:
            pass
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
