"""Top-down plan via FK lookup-table search -- NO MOTION.

The SDK's analytic IK fails near-vertical (J2<40) configurations even
though FK proves they exist.  This script scans the joint subspace
(J1 = can azimuth, J4=0, J5 wrist pitch for tool-down, J2/J3 grid), runs
FK on every sample and picks the configurations whose flange lands on the
planned hover / grasp poses.  Jaw heading (J6) is solved analytically.
"""
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))

import numpy as np

import auto_grasp as ag
from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import load_config
from utils.rigid_transform import pose_to_transform, transform_to_pose

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")
APPROACH_TO_CAN = 0.108
Z_CORRECTION = 0.03
TCP_DROP = 0.268  # flange -> TCP along tool Z (operator-calibrated)

config = load_config(CONFIG_PATH)
ag.apply_tuning(config)

runtime = QRRecognitionRuntime(config_path=CONFIG_PATH, qr_config=config)
init = runtime.control("initialize", {})
if not init.get("accepted"):
    print("initialize failed:", json.dumps(init, ensure_ascii=False))
    raise SystemExit(1)
robot = runtime._robot

try:
    time.sleep(0.4)
    start_pose = [float(v) for v in robot.get_current_pose()]
    start_joints = [float(j) for j in robot.get_current_joint()]
    print("start joints:", np.round(start_joints, 2).tolist())

    # ---- recognize at the current pose ----
    positions = []
    for attempt in range(3):
        det, reason = ag.try_recognize(runtime, attempt)
        if det is None:
            print(f"recognition {attempt + 1}/3 failed ({reason})")
            continue
        marker = ag.camera_marker_in_base(config, det["robot_pose"], det["T_camera_marker"])
        positions.append(np.array(marker[:3, 3]))
        print(f"recognition {attempt + 1}/3: {np.round(positions[-1], 4).tolist()}")
    if not positions:
        with open(ag.LAST_MARKER_PATH, encoding="utf-8") as fh:
            positions = [np.array(json.load(fh), dtype=float)]
        print("recognition failed; using last_marker.json (PLANNING ONLY)")
    marker = np.median(np.stack(positions), axis=0)
    print(f"marker: {np.round(marker, 4).tolist()}")

    normal_out = np.array([-marker[0], -marker[1], 0.0])
    normal_out /= float(np.linalg.norm(normal_out))
    direction_in = -normal_out
    can = marker + APPROACH_TO_CAN * direction_in + np.array([0.0, 0.0, Z_CORRECTION])
    print(f"can center: {np.round(can, 4).tolist()}  radius={float(np.hypot(can[0], can[1])):.3f}")

    azimuth = float(np.degrees(np.arctan2(can[1], can[0])))
    jaw_h = np.cross(direction_in, [0.0, 0.0, 1.0])
    jaw_h /= float(np.linalg.norm(jaw_h))
    print(f"can azimuth (J1 target): {azimuth:.1f} deg; jaw span: {np.round(jaw_h, 3).tolist()}")

    # ---- FK lookup table over (J2, J3), J5 two wrist pitches ----
    print("\nscanning FK table (J1=azimuth, J4=0, J6=0) ...")
    table = []
    for j2 in np.arange(10, 105, 2.5):
        for j3 in np.arange(-95, 45, 2.5):
            for j5 in (-90.0, -120.0, -60.0):
                joints = [round(azimuth, 2), float(j2), float(j3), 0.0, float(j5), 0.0]
                fk = robot.arm.rm_algo_forward_kinematics(joints, 1)
                R = pose_to_transform(list(fk))[:3, :3]
                tz = R[:3, 2]
                tilt = float(np.degrees(np.arccos(np.clip(-tz[2], -1, 1))))
                if tilt > 15.0:  # keep tool within 15 deg of straight down
                    continue
                r = float(np.hypot(fk[0], fk[1]))
                table.append({
                    "joints": joints, "xyz": np.array(fk[:3]), "tilt": tilt, "r": r,
                })
    print(f"tool-down(<=15deg) configurations found: {len(table)}")
    print("flange (z, r) envelope per z-band:")
    for zlo in np.arange(0.55, 0.95, 0.05):
        band = [x for x in table if zlo <= x["xyz"][2] < zlo + 0.05]
        if band:
            b = max(band, key=lambda x: x["r"])
            print(f"  z {zlo:.2f}-{zlo + 0.05:.2f}: max r = {b['r']:.3f} "
                  f"(tilt {b['tilt']:.1f} deg, J={np.round(b['joints'], 1).tolist()})")

    def find(label, flange_target):
        best = None
        for row in table:
            err = float(np.linalg.norm(row["xyz"] - flange_target)) + row["tilt"] * 0.002
            if best is None or err < best[0]:
                best = (err, row)
        err, row = best
        delta = ag.joint_delta(row["joints"], start_joints)
        j2 = row["joints"][1]
        ok = err < 0.012 and j2 <= ag.MAX_J2_DEG
        print(f"{label}: target={np.round(flange_target, 4).tolist()}")
        print(f"    joints={np.round(row['joints'], 2).tolist()}  "
              f"pos_err={err * 1000:.1f}mm  tilt={row['tilt']:.1f}deg  J2={j2:.1f}  "
              f"max_step_from_start={delta:.1f}deg  [{'OK' if ok else 'PROBLEM'}]")
        return row, err

    hover_flange = can + np.array([0.0, 0.0, 0.05 + TCP_DROP])
    grasp_flange = can + np.array([0.0, 0.0, TCP_DROP])
    print("\n== plan ==")
    hover_row, e1 = find("hover  (TCP 5cm above can center)", hover_flange)
    grasp_row, e2 = find("grasp  (TCP at can center, fingers in slots)", grasp_flange)
    if hover_row and grasp_row:
        drop = float(hover_flange[2] - grasp_flange[2])
        print(f"\ndescent: vertical {drop * 1000:.0f} mm "
              f"(hover joints -> grasp joints), grip NOT actuated")
        print("hover  J:", np.round(hover_row["joints"], 2).tolist())
        print("grasp  J:", np.round(grasp_row["joints"], 2).tolist())
finally:
    try:
        runtime.shutdown()
    except Exception:
        pass
