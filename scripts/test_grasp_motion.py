"""Slow motion test for the QR grasp plan.

This script recognizes CAN_A, plans the grasp, and moves the robot to the
pre-grasp pose in small Cartesian steps.  It does not close the gripper and
does not move into the grasp pose unless --to-grasp is given.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import DEFAULT_QR_CONFIG, camera_marker_in_base, load_config, plan_grasp, sdk_pose_from_tcp, tcp_pose_from_sdk
from utils.rigid_transform import pose_difference, pose_to_transform


def interpolate_pose(start, end, fraction):
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)
    position = start[:3] + (end[:3] - start[:3]) * fraction
    r_start = cv2.Rodrigues(start[3:])[0]
    r_end = cv2.Rodrigues(end[3:])[0]
    relative = cv2.Rodrigues(r_end @ r_start.T)[0].reshape(3)
    rotation = cv2.Rodrigues(relative * fraction)[0] @ r_start
    return np.concatenate([position, cv2.Rodrigues(rotation)[0].reshape(3)]).tolist()


def move_steps(robot, start, target, speed, step_m, label):
    distance, angle = pose_difference(pose_to_transform(start), pose_to_transform(target))
    steps = max(1, int(math.ceil(distance / max(0.01, step_m))))
    print(f"{label}: start={np.round(start, 4).tolist()} target={np.round(target, 4).tolist()} "
          f"distance={distance:.3f}m angle={angle:.1f}deg steps={steps} speed={speed}%")
    previous = list(start)
    for index in range(1, steps + 1):
        pose = interpolate_pose(start, target, index / steps)
        if not robot.movel(pose, v=speed, r=0, block=1):
            raise RuntimeError(f"{label} move failed at step {index}")
        actual = robot.get_current_pose()
        if actual is None:
            raise RuntimeError(f"{label} pose unavailable at step {index}")
        delta, rot = pose_difference(pose_to_transform(actual), pose_to_transform(pose))
        print(f"  step {index}/{steps}: target={np.round(pose, 4).tolist()} "
              f"actual_error={delta * 1000:.1f}mm/{rot:.2f}deg")
        if delta > 0.005 or rot > 2.0:
            raise RuntimeError(f"{label} tracking error too large at step {index}")
        previous = actual


def joint_move(robot, target, speed, label):
    print(f"{label}: joint-space movej_p target={np.round(target, 4).tolist()} speed={speed}%")
    if not robot.movej_p(target, v=speed, r=0, block=1):
        raise RuntimeError(f"{label} movej_p failed")
    actual = robot.get_current_pose()
    if actual is None:
        raise RuntimeError(f"{label} pose unavailable")
    delta, rot = pose_difference(pose_to_transform(actual), pose_to_transform(target))
    print(f"  actual={np.round(actual, 4).tolist()} error={delta * 1000:.1f}mm/{rot:.2f}deg")
    if delta > 0.005 or rot > 2.0:
        raise RuntimeError(f"{label} tracking error too large")


def main():
    parser = argparse.ArgumentParser(description="Slow QR grasp motion test")
    parser.add_argument("--qr-config", default=str(DEFAULT_QR_CONFIG))
    parser.add_argument("--target-id", default="CAN_A")
    parser.add_argument("--speed", type=int, default=3)
    parser.add_argument("--grasp-speed", type=int, default=2)
    parser.add_argument("--step-m", type=float, default=0.04)
    parser.add_argument("--to-grasp", action="store_true", help="also move to the grasp pose (gripper stays open)")
    parser.add_argument("--joint-motion", action="store_true",
                        help="use joint-space movej_p instead of straight-line movel (needed near singularities)")
    parser.add_argument("--translate-only", action="store_true",
                        help="keep the current orientation and only translate to the QR-planned grasp position")
    parser.add_argument("--marker-center", action="store_true",
                        help="ignore the taught T_marker_tcp: grasp point = QR center, pre-grasp = 8cm along the marker normal")
    parser.add_argument("--execute", action="store_true", help="actually move; otherwise only print the plan")
    args = parser.parse_args()

    config = load_config(args.qr_config)
    runtime = QRRecognitionRuntime(config_path=args.qr_config, qr_config=config)
    try:
        init = runtime.control("initialize", {})
        print("initialize accepted:", init.get("accepted"), init.get("devices"))
        if not init.get("accepted"):
            return 1
        result = runtime.recognize({"task_id": "motion-test", "target_id": args.target_id, "timeout_ms": 25000})
        if not result.get("success"):
            print("recognize failed:", result.get("failure_reason"))
            return 1
        target = result["recognition_result"]["targets"][0]
        plan = plan_grasp(config, target, target["robot_pose"])
        marker_pose = camera_marker_in_base(config, target["robot_pose"], target["T_camera_marker"])
        marker_pos = marker_pose[:3, 3]
        marker_z = marker_pose[:3, 2]
        marker_z = marker_z / np.linalg.norm(marker_z)
        print("marker_in_base:", np.round(marker_pos, 4).tolist(),
              "normal:", np.round(marker_z, 4).tolist())
        if args.marker_center:
            approach_distance = float(config["cans"][args.target_id].get("approach_distance_m", 0.08))
            pre_pos = marker_pos - approach_distance * marker_z
            plan["pre_grasp_pose"][:3] = pre_pos.tolist()
            plan["grasp_pose"][:3] = marker_pos.tolist()
            print(f"marker-center mode: grasp point = QR center, "
                  f"pre-grasp = {approach_distance * 1000:.0f}cm along -marker Z (no taught offset)")
        print("T_base_marker:", np.round(plan["T_base_marker"], 4).tolist())
        print("pre_grasp_tcp:", np.round(plan["pre_grasp_pose"], 4).tolist())
        print("grasp_tcp:    ", np.round(plan["grasp_pose"], 4).tolist())
        print("lift_tcp:     ", np.round(plan["lift_pose"], 4).tolist())

        robot = runtime._robot
        current = robot.get_current_pose()
        if current is None:
            print("robot pose unavailable")
            return 1
        time.sleep(0.3)
        current_again = robot.get_current_pose()
        delta, angle = pose_difference(pose_to_transform(current), pose_to_transform(current_again))
        print(f"current_sdk_pose: {np.round(current, 4).tolist()} stationary={delta * 1000:.2f}mm/{angle:.2f}deg")
        if delta > 0.001 or angle > 0.2:
            print("robot is not stationary; refusing to move")
            return 1

        pre_sdk = sdk_pose_from_tcp(config, plan["pre_grasp_pose"])
        grasp_sdk = sdk_pose_from_tcp(config, plan["grasp_pose"])
        if args.translate_only or args.marker_center:
            current_tcp = tcp_pose_from_sdk(config, current_again)
            pre_tcp = list(plan["pre_grasp_pose"])
            grasp_tcp = list(plan["grasp_pose"])
            pre_tcp[3:] = current_tcp[3:]
            grasp_tcp[3:] = current_tcp[3:]
            pre_sdk = sdk_pose_from_tcp(config, pre_tcp)
            grasp_sdk = sdk_pose_from_tcp(config, grasp_tcp)
            print("orientation locked to current TCP; positions from live QR detection")
        print("pre_grasp_sdk:", np.round(pre_sdk, 4).tolist())
        print("grasp_sdk:    ", np.round(grasp_sdk, 4).tolist())
        if not args.execute:
            print("dry-run only; pass --execute to move")
            return 0

        if args.joint_motion:
            joint_move(robot, pre_sdk, args.speed, "pre_grasp")
            if args.to_grasp:
                joint_move(robot, grasp_sdk, args.grasp_speed, "grasp")
        else:
            move_steps(robot, current, pre_sdk, args.speed, args.step_m, "pre_grasp")
            if args.to_grasp:
                move_steps(robot, pre_sdk, grasp_sdk, args.grasp_speed, args.step_m, "grasp")
        print("motion test complete; gripper not actuated")
        return 0
    except Exception as exc:
        print("motion test failed:", exc)
        try:
            runtime._robot.stop_motion()
        except Exception:
            pass
        return 1
    finally:
        try:
            runtime.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
