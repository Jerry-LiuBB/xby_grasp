import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(r"d:\lora_grasp", ".pydeps_cam"))
sys.path.insert(0, r"d:\lora_grasp")

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_difference, pose_to_transform

JOINT_TARGET = [19.72, 23.52, -120.61, -84.83, -56.69, 91.81]
PRE_GRASP_SDK = [-0.4328, -0.0332, 0.5098, 2.984, -1.426, 2.646]
DISTANCE_M = 0.08
SPEED = 2
STEP_M = 0.02


def interpolate_pose(start, end, fraction):
    start = np.asarray(start, float)
    end = np.asarray(end, float)
    position = start[:3] + (end[:3] - start[:3]) * fraction
    r_start = cv2.Rodrigues(start[3:])[0]
    r_end = cv2.Rodrigues(end[3:])[0]
    relative = cv2.Rodrigues(r_end @ r_start.T)[0].reshape(3)
    rotation = cv2.Rodrigues(relative * fraction)[0] @ r_start
    return np.concatenate([position, cv2.Rodrigues(rotation)[0].reshape(3)]).tolist()


robot = RealManRobot()
print("connect:", robot.connect())
print("pose_before:", robot.get_current_pose())
print("movej_pregrasp:", robot.movej(JOINT_TARGET, v=3, r=0, block=1))
time.sleep(0.3)
current = robot.get_current_pose()
print("current:", np.round(current, 4).tolist(), "joint:", [round(v, 2) for v in robot.get_current_joint()])
delta, angle = pose_difference(pose_to_transform(current), pose_to_transform(PRE_GRASP_SDK))
print(f"pregrasp_error={delta * 1000:.1f}mm/{angle:.2f}deg")
if delta > 0.003 or angle > 1.0:
    raise SystemExit("pre-grasp not reached")

pose_a = robot.get_current_pose()
time.sleep(0.4)
pose_b = robot.get_current_pose()
move, move_angle = pose_difference(pose_to_transform(pose_a), pose_to_transform(pose_b))
print(f"stationary={move * 1000:.2f}mm/{move_angle:.2f}deg")
if move > 0.001 or move_angle > 0.2:
    raise SystemExit("robot is not stationary")

rotation = pose_to_transform(pose_b)[:3, :3]
tool_z = rotation @ np.array([0.0, 0.0, 1.0])
print("tool/camera Z:", np.round(tool_z, 4).tolist())
if tool_z[2] > 0.6:
    raise SystemExit(f"refusing: tool Z points upward {np.round(tool_z, 3).tolist()}")
target = list(pose_b)
target[:3] = (np.array(pose_b[:3]) + DISTANCE_M * tool_z).tolist()
print("target:", np.round(target, 4).tolist(),
      "base_Z_mm:", round(float(DISTANCE_M * tool_z[2]) * 1000, 2))

steps = max(1, int(math.ceil(DISTANCE_M / STEP_M)))
try:
    for index in range(1, steps + 1):
        pose = interpolate_pose(pose_b, target, index / steps)
        if not robot.movel(pose, v=SPEED, r=0, block=1):
            raise RuntimeError(f"movel failed at step {index}")
        actual = robot.get_current_pose()
        tracked, tracked_angle = pose_difference(pose_to_transform(actual), pose_to_transform(pose))
        print(f"  step {index}/{steps}: actual={np.round(actual, 4).tolist()} "
              f"error={tracked * 1000:.1f}mm/{tracked_angle:.2f}deg")
        if tracked > 0.005 or tracked_angle > 1.0:
            raise RuntimeError("tracking error too large")
    print("8cm insertion complete; gripper not actuated")
finally:
    print("err:", robot._get_current_state().get("err"))
    robot.disconnect()
