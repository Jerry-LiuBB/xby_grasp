import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(r"d:\lora_grasp", ".pydeps_cam"))
sys.path.insert(0, r"d:\lora_grasp")

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_to_transform

robot = RealManRobot()
print("connect:", robot.connect())
euler = robot.get_current_pose()[3:]
print("euler:", euler)
sdk = robot.arm.rm_algo_euler2matrix(list(euler))
data = np.array(list(sdk.data), float).reshape(4, 4)
work = pose_to_transform([0, 0, 0] + list(euler))
print("sdk_matrix:\n", np.round(data, 4))
print("our_matrix:\n", np.round(work, 4))
print("max_abs_diff:", float(np.max(np.abs(data - work))))
robot.disconnect()
