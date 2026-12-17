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
from utils.qr_grasp import load_config, plan_grasp, sdk_pose_from_tcp, tcp_pose_from_sdk
from utils.rigid_transform import pose_difference, pose_to_transform

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")
TARGET_ID = "CAN_A"
SPEED = 2
STEP_M = 0.02
MAX_ORIENTATION_DEG = 25.0
MAX_LATERAL_M = 0.06


def interpolate_pose(start, end, fraction):
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)
    position = start[:3] + (end[:3] - start[:3]) * fraction
    r_start = cv2.Rodrigues(start[3:])[0]
    r_end = cv2.Rodrigues(end[3:])[0]
    relative = cv2.Rodrigues(r_end @ r_start.T)[0].reshape(3)
    rotation = cv2.Rodrigues(relative * fraction)[0] @ r_start
    return np.concatenate([position, cv2.Rodrigues(rotation)[0].reshape(3)]).tolist()


config = load_config(CONFIG_PATH)
runtime = QRRecognitionRuntime(config_path=CONFIG_PATH, qr_config=config)
try:
    init = runtime.control("initialize", {})
    print("initialize accepted:", init.get("accepted"))
    if not init.get("accepted"):
        raise SystemExit(1)
    result = runtime.recognize({"task_id": "straight-to-can", "target_id": TARGET_ID, "timeout_ms": 25000})
    if not result.get("success"):
        raise SystemExit(f"recognize failed: {result.get('failure_reason')}")
    target = result["recognition_result"]["targets"][0]
    plan = plan_grasp(config, target, target["robot_pose"])
    print("T_base_marker:", np.round(plan["T_base_marker"], 4).tolist())
    print("grasp_tcp:", np.round(plan["grasp_pose"], 4).tolist())
    print("pre_grasp_tcp:", np.round(plan["pre_grasp_pose"], 4).tolist())

    robot = runtime._robot
    current_a = robot.get_current_pose()
    time.sleep(0.4)
    current_b = robot.get_current_pose()
    move, move_angle = pose_difference(pose_to_transform(current_a), pose_to_transform(current_b))
    print("current_sdk:", np.round(current_b, 4).tolist(), f"stationary={move * 1000:.2f}mm/{move_angle:.2f}deg")
    if move > 0.001 or move_angle > 0.2:
        raise SystemExit("robot is not stationary")

    current_tcp = tcp_pose_from_sdk(config, current_b)
    grasp_tcp = plan["grasp_pose"]
    delta = np.array(grasp_tcp[:3]) - np.array(current_tcp[:3])
    rotation = pose_to_transform(current_tcp)[:3, :3]
    tool_z = rotation @ np.array([0.0, 0.0, 1.0])
    along = float(delta.dot(tool_z))
    lateral = float(np.linalg.norm(delta - along * tool_z))
    orientation = float(np.degrees(np.linalg.norm(
        cv2.Rodrigues(pose_to_transform(grasp_tcp)[:3, :3] @ rotation.T)[0])))
    print("current_tcp:", np.round(current_tcp, 4).tolist())
    print("tool_z:", np.round(tool_z, 4).tolist())
    print(f"to_grasp: distance={np.linalg.norm(delta) * 1000:.1f}mm "
          f"along_tool_z={along * 1000:.1f}mm lateral={lateral * 1000:.1f}mm "
          f"orientation={orientation:.2f}deg")
    if orientation > MAX_ORIENTATION_DEG:
        raise SystemExit("gripper orientation is not aligned with the planned grasp; aborting")
    if along < 0.05 or lateral > MAX_LATERAL_M:
        raise SystemExit("target is not in front of the gripper along its Z axis; aborting")

    grasp_sdk = sdk_pose_from_tcp(config, grasp_tcp)
    print("grasp_sdk:", np.round(grasp_sdk, 4).tolist())
    distance = float(np.linalg.norm(np.array(grasp_sdk[:3]) - np.array(current_b[:3])))
    steps = max(1, int(math.ceil(distance / STEP_M)))
    print(f"straight move: distance={distance * 1000:.1f}mm steps={steps} speed={SPEED}%")
    try:
        for index in range(1, steps + 1):
            pose = interpolate_pose(current_b, grasp_sdk, index / steps)
            if not robot.movel(pose, v=SPEED, r=0, block=1):
                raise RuntimeError(f"movel failed at step {index}")
            actual = robot.get_current_pose()
            tracked, tracked_angle = pose_difference(pose_to_transform(actual), pose_to_transform(pose))
            print(f"  step {index}/{steps}: actual={np.round(actual, 4).tolist()} "
                  f"error={tracked * 1000:.1f}mm/{tracked_angle:.2f}deg")
            if tracked > 0.005 or tracked_angle > 1.0:
                raise RuntimeError("tracking error too large")
        print("straight-line motion complete; gripper not actuated")
    finally:
        print("err:", robot._get_current_state().get("err"))
finally:
    try:
        runtime.shutdown()
    except Exception:
        pass
