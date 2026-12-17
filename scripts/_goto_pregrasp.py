import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(r"d:\lora_grasp", ".pydeps_cam"))
sys.path.insert(0, r"d:\lora_grasp")

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_difference, pose_to_transform

PRE_GRASP_SDK = [-0.4328, -0.0332, 0.5098, 2.984, -1.426, 2.646]
JOINT_TARGET = [19.72, 23.52, -120.61, -84.83, -56.69, 91.81]

robot = RealManRobot()
print("connect:", robot.connect())
print("pose_before:", robot.get_current_pose())
print("joint_before:", robot.get_current_joint())
print("err:", robot._get_current_state().get("err"))

forward = robot.arm.rm_algo_forward_kinematics(JOINT_TARGET, 1)
fk = list(forward)
delta, angle = pose_difference(pose_to_transform(fk), pose_to_transform(PRE_GRASP_SDK))
print("fk_pose:", np.round(fk, 4).tolist())
print(f"fk_vs_target={delta * 1000:.2f}mm/{angle:.2f}deg")
if delta > 0.002 or angle > 0.5:
    raise SystemExit("IK solution does not match the pre-grasp pose")

print("movej:", robot.movej(JOINT_TARGET, v=2, r=0, block=1))
actual = robot.get_current_pose()
print("pose_after:", actual)
print("joint_after:", robot.get_current_joint())
if actual is not None:
    delta, angle = pose_difference(pose_to_transform(actual), pose_to_transform(PRE_GRASP_SDK))
    print(f"pose_error={delta * 1000:.1f}mm/{angle:.2f}deg")
print("err_after:", robot._get_current_state().get("err"))
robot.disconnect()
