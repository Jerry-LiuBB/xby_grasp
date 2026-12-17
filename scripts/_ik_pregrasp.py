import os
import sys
from ctypes import c_float

import numpy as np

sys.path.insert(0, os.path.join(r"d:\lora_grasp", ".pydeps_cam"))
sys.path.insert(0, r"d:\lora_grasp")

from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
from robot.realman_robot import RealManRobot

PRE_GRASP_SDK = [-0.4328, -0.0332, 0.5098, 2.984, -1.426, 2.646]


def wrapped_distance(a, b):
    diff = np.array(a[:6]) - np.array(b[:6])
    diff = (diff + 180.0) % 360.0 - 180.0
    return float(np.linalg.norm(diff))


robot = RealManRobot()
print("connect:", robot.connect())
print("pose:", robot.get_current_pose())
joints = robot.get_current_joint()
print("joints:", [round(v, 2) for v in joints])
print("err:", robot._get_current_state().get("err"))
params = rm_inverse_kinematics_params_t(list(joints) + [0.0], PRE_GRASP_SDK, 1)
result = robot.arm.rm_algo_inverse_kinematics_all(params)
print("ik_result:", result.result, "num:", result.num)
for seed in ([0.0] * 6, [0.0, -30.0, 90.0, 0.0, 60.0, 0.0], [0.0, 0.0, 0.0, -90.0, 0.0, 0.0]):
    seed_params = rm_inverse_kinematics_params_t(list(seed) + [0.0], PRE_GRASP_SDK, 1)
    seed_result = robot.arm.rm_algo_inverse_kinematics_all(seed_params)
    print("seed", seed, "result:", seed_result.result, "num:", seed_result.num)
    for index in range(max(0, seed_result.num)):
        solution = list(seed_result.q_solve[index])
        limit = robot.arm.rm_algo_ikine_check_joint_position_limit((c_float * len(solution))(*solution))
        distance = wrapped_distance(solution, seed)
        print(f"  q{index}: {[round(v, 2) for v in solution[:6]]} limit={limit} distance_to_seed={distance:.1f}")
robot.disconnect()
