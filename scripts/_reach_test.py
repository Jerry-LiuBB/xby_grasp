"""Decisive reach test for the top-down grasp -- NO MOTION.

1. FK-sample joint space to find the true max flange height with tool Z
   pointing DOWN (the wrist fold costs effective length).
2. Try flag-0 (seedless) IK for the required hover/grasp flange poses.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))

import numpy as np

import auto_grasp as ag
from utils.qr_grasp import load_config

config = load_config(os.path.join(ROOT, "config", "qr_grasp.local.json"))
ag.apply_tuning(config)

from robot.realman_robot import RealManRobot  # noqa: E402

robot = RealManRobot()
robot.connect()

try:
    print("== FK sample: flange height with tool Z DOWN ==")
    best = None
    for j2 in (60, 75, 90, 100):
        for j3 in (-30, 0, 30):
            for j5 in (-90, -105, -120, 120):
                joints = [0.0, float(j2), float(j3), 0.0, float(j5), 0.0]
                fk = robot.arm.rm_algo_forward_kinematics(joints, 1)
                z, r = float(fk[2]), float(np.hypot(fk[0], fk[1]))
                if best is None or z > best[0]:
                    best = (z, r, joints)
    print(f"max flange z with tool-down wrist: {best[0]:.3f} m at radius {best[1]:.3f} m")
    print(f"   joints: {np.round(best[2], 1).tolist()}")

    print("\n== FK sample: max flange height overall (any wrist) ==")
    best_any = None
    for j2 in (75, 90, 100):
        for j3 in (-10, 0, 10):
            joints = [0.0, float(j2), float(j3), 0.0, 0.0, 0.0]
            fk = robot.arm.rm_algo_forward_kinematics(joints, 1)
            z = float(fk[2])
            if best_any is None or z > best_any[0]:
                best_any = (z, np.round(joints, 1).tolist())
    print(f"max flange z overall: {best_any[0]:.3f} m at joints {best_any[1]}")

    # required poses for the operator's flow, tool Z down, above the can
    # center (corrected +3 cm): can center z ~= 0.527
    can_z = 0.527
    targets = [
        ("hover TCP +5 cm above can", 0.527 + 0.05 + 0.268),
        ("hover TCP +0 cm above can", 0.527 + 0.268),
        ("grasp fingers in top slots (TCP +2 cm)", 0.527 + 0.02 + 0.268),
    ]
    print("\n== flag-0 (seedless) IK for the required flange heights, r=0.45 m ==")
    for label, z in targets:
        pose = [0.45, 0.0, z, -np.pi, 0.0, 0.0]
        code, sol = None, None
        try:
            from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
            params = rm_inverse_kinematics_params_t(q_in=None, q_pose=[float(v) for v in pose], flag=0)
            code, res = robot._split_sdk_result(robot.arm.rm_algo_inverse_kinematics(params))
            sol = res
        except Exception as exc:
            print(f"{label}: flag-0 attempt error: {exc}")
            continue
        if code == 0 and sol:
            fk = robot.arm.rm_algo_forward_kinematics([float(s) for s in sol], 1)
            err = float(np.linalg.norm(np.array(fk[:3]) - np.array(pose[:3])))
            print(f"{label}: flange z={z:.3f} -> joints={np.round(sol, 1).tolist()} "
                  f"J2={sol[1]:.1f} fk_err={err * 1000:.1f}mm")
        else:
            print(f"{label}: flange z={z:.3f} -> NO SOLUTION (code={code})")
finally:
    robot.disconnect()
