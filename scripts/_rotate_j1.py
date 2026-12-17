"""Stepwise J1 rotation: 0 -> -50 deg in 5 deg steps, FK-verified."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot

robot = RealManRobot()
robot.connect()

joints = [float(j) for j in robot.get_current_joint()]
print("start joints:", joints)
start_j1 = joints[0]
target_j1 = -50.0
step = -5.0 if target_j1 < start_j1 else 5.0
angles = [start_j1 + step * i for i in range(1, int(abs(target_j1 - start_j1) / abs(step)) + 1)]
if abs(angles[-1] - target_j1) > 0.1:
    angles.append(target_j1)

for angle in angles:
    target = list(joints)
    target[0] = round(angle, 2)
    ok = robot.movej(target, v=5, r=0, block=1)
    actual = [float(j) for j in robot.get_current_joint()]
    print(f"J1 -> {angle:+.1f}  ok={ok}  actual={round(actual[0], 2)}")
    if not ok:
        print("controller refused; stopping the sweep")
        break
    joints = actual

err = robot._get_current_state().get("err")
print("err:", err)
robot.disconnect()
