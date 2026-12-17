"""Print target joints for the observation pose (read-only, no motion)."""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot
from scripts.auto_grasp import aim_pose

robot = RealManRobot()
robot.connect()
try:
    marker = np.array([-0.5165, 0.073, 0.4848])
    pose = aim_pose(marker, [1.0, 0.05, 0.10], 0.30)
    print("aim flange pose:", np.round(pose, 4).tolist())
    from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
    joints = [float(j) for j in robot.get_current_joint()]
    params = rm_inverse_kinematics_params_t(q_in=joints, q_pose=[float(v) for v in pose], flag=1)
    code, sol = robot._split_sdk_result(robot.arm.rm_algo_inverse_kinematics(params))
    print("IK code:", code)
    if code == 0:
        print("TARGET JOINTS (deg):")
        for i, s in enumerate(sol, 1):
            print(f"  J{i}: {s:8.2f}")
        print("current joints:", [round(j, 2) for j in joints])
        fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
        print("fk of solution:", np.round(fk[:6], 4).tolist())
finally:
    robot.disconnect()
