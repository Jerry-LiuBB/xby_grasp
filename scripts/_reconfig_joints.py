"""Stepwise joint reconfiguration to the verified observation shape.

Morphs the arm from the rotated-home shape to the operator-verified
observation configuration in small joint-space steps (<=10 deg per joint),
each step FK-checked against the commanded joints.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot

# Observation shape that recognized the tag on 12-10 (solve [-0.466, 0.053,
# 0.495] passed the trust gate from this shape).
TARGET = [0.0, 97.09, -111.57, 0.1, -84.24, 0.06]

robot = RealManRobot()
robot.connect()

start = [float(j) for j in robot.get_current_joint()]
print("start:", [round(v, 2) for v in start])

deltas = [t - s for s, t in zip(start, TARGET)]
steps = max(1, int(max(abs(d) for d in deltas) / 10.0) + 1)
print(f"max delta={max(abs(d) for d in deltas):.1f} deg, steps={steps}")

for i in range(1, steps + 1):
    target = [s + d * i / steps for s, d in zip(start, deltas)]
    ok = robot.movej([round(v, 3) for v in target], v=8, r=0, block=1)
    actual = [float(j) for j in robot.get_current_joint()]
    err = max(abs(a - t) for a, t in zip(actual, target))
    print(f"step {i}/{steps}: ok={ok} joint_err={err:.2f}deg  j1={actual[0]:.1f} j2={actual[1]:.1f} "
          f"j3={actual[2]:.1f} j4={actual[3]:.1f} j5={actual[4]:.1f} j6={actual[5]:.1f}")
    if not ok or err > 3.0:
        print("refused / deviated; stopping")
        break

print("err:", robot._get_current_state().get("err"))
robot.disconnect()
