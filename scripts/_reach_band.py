"""Fine FK grid: exact flange work band with tool Z DOWN -- NO MOTION."""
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
    print("== FK fine grid: tool Z DOWN (J5=-90/-120, J1 at can azimuth) ==")
    rows = []
    for j1 in (0, 15, 30):
        for j2 in np.arange(20, 105, 5):
            for j3 in np.arange(-70, 45, 5):
                for j5 in (-90, -120):
                    joints = [float(j1), float(j2), float(j3), 0.0, float(j5), 0.0]
                    fk = robot.arm.rm_algo_forward_kinematics(joints, 1)
                    z = float(fk[2])
                    r = float(np.hypot(fk[0], fk[1]))
                    rows.append((z, r, joints))
    rows.sort(reverse=True)
    print("top tool-down flange heights (z, radius, joints):")
    for z, r, joints in rows[:8]:
        print(f"  z={z:.3f} r={r:.3f} J={np.round(joints, 1).tolist()}")
    # reachable (z, r) envelope summary on a coarse z-banding
    print("\nmax radius per z-band (tool down):")
    for zlo in np.arange(0.30, 0.80, 0.05):
        band = [x for x in rows if zlo <= x[0] < zlo + 0.05]
        if band:
            print(f"  z {zlo:.2f}-{zlo + 0.05:.2f}: max r = {max(x[1] for x in band):.3f}")
finally:
    robot.disconnect()
