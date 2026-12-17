"""Stepwise morph to the pre-grasp configuration (TCP at the tag, level
entry orientation).

The pre-grasp flange sits behind the tag (~165 deg azimuth) while the arm
rests on the +X side (J1 ~ -15 deg): a single movej needs a ~180 deg J1
jump and is refused by the branch-flip guard.  This script walks the arm
there in small joint-space steps (<=8 deg per joint per step), each step
verified against the commanded joints, so the half turn happens watched.
The resulting shape is also a good head-on recognition pose for the main
grasp run.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

import numpy as np

from robot.realman_robot import RealManRobot
from utils.qr_grasp import load_config, sdk_pose_from_tcp
from utils.rigid_transform import transform_to_pose

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")
MAX_J2_DEG = 100.0

config = load_config(CONFIG_PATH)
with open(os.path.join(ROOT, "dataset", "qr_observations", "last_marker.json"),
          encoding="utf-8") as fh:
    marker = np.array(json.load(fh), dtype=float)
approach = float(config["cans"][config["grasp_runtime"]["target_id"]]["approach_distance_m"])

# Same geometry as auto_grasp phase 2/3: can faces the base, can center is
# approach_distance BEHIND the tag, tool Z (tool X up) is the entry axis.
normal_out = np.array([-marker[0], -marker[1], 0.0])
normal_out /= float(np.linalg.norm(normal_out))
direction_in = -normal_out
grasp_pos = marker + approach * direction_in
pre_pos = grasp_pos + approach * (-direction_in)  # == marker
print("marker:", np.round(marker, 4).tolist(),
      "direction_in:", np.round(direction_in, 4).tolist(),
      "can center:", np.round(grasp_pos, 4).tolist())

z_axis = direction_in
x_axis = np.array([0.0, 0.0, 1.0])
y_axis = np.cross(z_axis, x_axis)
rot = np.eye(4)
rot[:3, 0], rot[:3, 1], rot[:3, 2] = x_axis, y_axis, z_axis
rpy = [float(v) for v in transform_to_pose(rot)[3:]]
pre_tcp = [float(pre_pos[0]), float(pre_pos[1]), float(pre_pos[2])] + rpy
pre_sdk = sdk_pose_from_tcp(config, pre_tcp)
print("pre TCP:", np.round(pre_tcp, 4).tolist())
print("pre SDK pose:", np.round(pre_sdk, 4).tolist())

robot = RealManRobot()
robot.connect()

from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
seed = [float(j) for j in robot.get_current_joint()]
print("start joints:", np.round(seed, 2).tolist())
params = rm_inverse_kinematics_params_t(q_in=[float(v) for v in seed],
                                        q_pose=[float(v) for v in pre_sdk], flag=1)
code, solution = robot._split_sdk_result(robot.arm.rm_algo_inverse_kinematics(params))
if code != 0:
    print("IK failed; aborting")
    raise SystemExit(1)
solution = [float(s) for s in solution]
print("IK solution:", np.round(solution, 2).tolist())
if solution[1] > MAX_J2_DEG:
    print(f"J2={solution[1]:.1f} deg exceeds ground-collision limit {MAX_J2_DEG}; aborting")
    raise SystemExit(1)
fk = robot.arm.rm_algo_forward_kinematics(solution, 1)
print("FK(solution) pose:", np.round(fk, 4).tolist())

start = seed
deltas = [t - s for s, t in zip(start, solution)]
steps = max(1, int(max(abs(d) for d in deltas) / 8.0) + 1)
print(f"max delta={max(abs(d) for d in deltas):.1f} deg, steps={steps}")

for i in range(1, steps + 1):
    target = [s + d * i / steps for s, d in zip(start, deltas)]
    ok = robot.movej([round(v, 3) for v in target], v=6, r=0, block=1)
    actual = [float(j) for j in robot.get_current_joint()]
    err = max(abs(a - t) for a, t in zip(actual, target))
    print(f"step {i}/{steps}: ok={ok} joint_err={err:.2f}deg joints={np.round(actual, 1).tolist()}")
    if not ok or err > 3.0:
        print("refused / deviated; stopping")
        break

print("err:", robot._get_current_state().get("err"))
robot.disconnect()
