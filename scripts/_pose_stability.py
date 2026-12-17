import sys
import time

import numpy as np

ROOT = r"d:\lora_grasp"
sys.path.insert(0, ROOT + r"\.pydeps_cam")
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_difference, pose_to_transform

robot = RealManRobot()
robot.connect()
try:
    for i in range(6):
        pose = robot.get_current_pose()
        joint = robot.get_current_joint()
        time.sleep(0.35)
        pose2 = robot.get_current_pose()
        delta, angle = pose_difference(pose_to_transform(pose), pose_to_transform(pose2))
        print(f"read {i}: pose={np.round(pose, 4).tolist()}")
        print(f"        joint={np.round(joint, 2).tolist()} "
              f"repeat_delta={delta * 1000:.2f}mm/{angle:.2f}deg")
finally:
    robot.disconnect()
