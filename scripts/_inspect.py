import os
import sys

import cv2

ROOT = r"d:\lora_grasp"
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from camera.realsense_camera import RealSenseCamera
from robot.realman_robot import RealManRobot
from utils.qr_grasp import load_config

config = load_config(os.path.join(ROOT, "config", "qr_grasp.local.json"))
color_size = tuple(config.get("camera", {}).get("color_size", (1920, 1080)))
camera = RealSenseCamera(color_size=color_size)
robot = RealManRobot()
if not robot.connect() or not camera.init():
    raise SystemExit("device init failed")
try:
    print("pose:", robot.get_current_pose())
    print("joint:", robot.get_current_joint())
    print("err:", robot._get_current_state().get("err"))
    for _ in range(8):
        camera.get_frames()
    color, _, _ = camera.get_frames()
    output = os.path.join(os.environ["TEMP"], "close_view.jpg")
    if color is not None:
        cv2.imwrite(output, color)
        print("SAVED", output)
finally:
    camera.stop()
    robot.disconnect()
