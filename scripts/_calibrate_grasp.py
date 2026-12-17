"""Calibrate the grasp entry from an operator-verified grasp pose.

The operator parks the arm at the true grasping shape (jaws seated in the
bracket slots, gripper closed on the can).  This script:
  1. reads that flange pose as the grasp target,
  2. moves to a head-on recognition pose, solves the tag position,
  3. derives enter_distance_m = (marker - grasp_flange) . tool_z, i.e. how
     far the flange travels along the entry axis from the tag to the
     verified grasp shape -- bypassing the T_flange_tcp / approach_distance
     coupling entirely.

Results are written to dataset/qr_observations/grasp_pose.json and
last_marker.json; marker_hint_m is printed for the config update.
"""
import json
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import auto_grasp as ag
from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import camera_marker_in_base, load_config
from utils.rigid_transform import inverse, pose_to_transform, transform


def solve_marker_position(config, det):
    """Frame-aware marker/camera solve (same logic as auto_grasp.main)."""
    marker = camera_marker_in_base(config, det["robot_pose"], det["T_camera_marker"])
    flange = pose_to_transform(det["robot_pose"])
    if config["robot_pose_frame"] == "tcp":
        flange = flange @ inverse(transform(config.get("T_flange_tcp"), "T_flange_tcp"))
    cam = (flange @ transform(config.get("T_flange_camera"), "T_flange_camera"))[:3, 3]
    return marker[:3, 3], cam

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")
OUT_PATH = os.path.join(ROOT, "dataset", "qr_observations", "grasp_pose.json")

config = load_config(CONFIG_PATH)
ag.apply_tuning(config)
cam_offset = np.asarray(config["T_flange_camera"], dtype=float)[:3, 3]

runtime = QRRecognitionRuntime(config_path=CONFIG_PATH, qr_config=config)
init = runtime.control("initialize", {})
if not init.get("accepted"):
    print("initialize failed:", json.dumps(init, ensure_ascii=False))
    raise SystemExit(1)
robot = runtime._robot

try:
    # ---- 1. grasp shape: reuse the saved operator-verified pose if present ----
    time.sleep(0.4)
    if os.path.exists(OUT_PATH):
        with open(OUT_PATH, encoding="utf-8") as fh:
            saved = json.load(fh)
        grasp_joints = [float(j) for j in saved["grasp_joints"]]
        grasp_pose = [float(v) for v in saved["grasp_flange_sdk_pose"]]
        print("loaded saved grasp pose from", OUT_PATH)
    else:
        grasp_joints = [float(j) for j in robot.get_current_joint()]
        grasp_pose = [float(v) for v in robot.get_current_pose()]
    R = pose_to_transform(grasp_pose)[:3, :3]
    tool_z = R[:, 2].copy()
    tool_z[2] = 0.0
    tool_z /= float(np.linalg.norm(tool_z))
    tool_x = R[:, 0]
    print("grasp joints:", np.round(grasp_joints, 2).tolist())
    print("grasp flange pose:", np.round(grasp_pose, 4).tolist())
    print("tool_z (level):", np.round(tool_z, 4).tolist(),
          "tool_x:", np.round(tool_x, 3).tolist())
    flange_radius = float(np.hypot(grasp_pose[0], grasp_pose[1]))
    if flange_radius < 0.25 or abs(tool_x[2]) < 0.9:
        print(f"this pose does not look like a seated grasp "
              f"(flange radius {flange_radius:.3f} m, tool_x up={tool_x[2]:.2f}); "
              "park the jaws in the bracket slots and rerun")
        raise SystemExit(1)

    # ---- 2. head-on recognition ----
    # Aiming straight at the (far) tag needs a big refold the IK won't give
    # from this shape; the tag still lands in-frame when aiming at this
    # nearer point (verified 12-10: recognized and solved from here).
    marker_guess = np.array([-0.2804, 0.0759, 0.4982])
    print("marker guess for aiming:", np.round(marker_guess, 4).tolist())
    # Seeding IK with the current (deep-grasp) joints lands on a far branch;
    # seed with the previously verified head-on recognition shape instead.
    ref_shape = [-15.17, 82.71, -137.97, 0.0, -34.73, 0.0]
    # ---- 2a. stepwise morph back to the known recognition shape ----
    joints_start = [float(j) for j in robot.get_current_joint()]
    deltas0 = [t - s for s, t in zip(joints_start, ref_shape)]
    steps = max(1, int(max(abs(d) for d in deltas0) / 8.0) + 1)
    print(f"morph to recognition shape: max delta={max(abs(d) for d in deltas0):.1f} deg, steps={steps}")
    for i in range(1, steps + 1):
        target = [s + d * i / steps for s, d in zip(joints_start, deltas0)]
        ok = robot.movej([round(v, 3) for v in target], v=6, r=0, block=1)
        actual = [float(j) for j in robot.get_current_joint()]
        err = max(abs(a - t) for a, t in zip(actual, target))
        print(f"morph {i}/{steps}: ok={ok} joint_err={err:.2f}deg")
        if not ok or err > 3.0:
            print("refused / deviated; aborting")
            raise SystemExit(1)
    time.sleep(0.3)
    joints_now = [float(j) for j in robot.get_current_joint()]
    aim = None
    for spec in ag.AIM_STANDOFFS:
        direction = ag.aim_direction(marker_guess, spec[:3])
        pose = ag.aim_pose(marker_guess, direction, spec[3], cam_offset)
        sol = ag.ik_solution(robot, pose, 1, ref_shape)
        if sol is None:
            continue
        if sol[1] > 100.0:
            print(f"aim J2={sol[1]:.1f} over ground limit; skip")
            continue
        deltas = [abs((s - j + 180) % 360 - 180) for s, j in zip(sol, joints_now)]
        if max(deltas) > ag.MAX_AIM_JOINT_STEP_DEG:
            print(f"aim needs joint jump {max(deltas):.1f} deg; skip")
            continue
        fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
        if float(np.linalg.norm(np.array(fk[:3]) - np.array(pose[:3]))) > 0.005:
            print("aim FK mismatch; skip")
            continue
        if not robot.movej([float(s) for s in sol], v=8, r=0, block=1):
            continue
        time.sleep(0.3)
        if not ag.fk_check(robot, pose, "aim", pos_tol=0.010, rot_tol=3.0):
            continue
        aim = pose
        break
    if aim is None:
        print("no feasible aim pose; aborting")
        raise SystemExit(1)
    detection, reason = ag.try_recognize(runtime, 99)
    if detection is None:
        print(f"recognition failed ({reason}); aborting")
        raise SystemExit(1)
    marker, cam = solve_marker_position(config, detection)
    print("marker:", np.round(marker, 4).tolist(), "cam:", np.round(cam, 4).tolist())

    # ---- 3. derive the entry distance along the tool axis ----
    enter_distance = float((marker - np.asarray(grasp_pose[:3])).dot(tool_z))
    lateral = float(np.linalg.norm((marker - np.asarray(grasp_pose[:3]))
                                   - enter_distance * tool_z))
    print(f"enter_distance_m = {enter_distance:.4f}  (lateral mismatch {lateral * 1000:.1f} mm)")

    # ---- 4. persist ----
    os.makedirs(os.path.dirname(OUT_PATH), exist_ok=True)
    with open(OUT_PATH, "w", encoding="utf-8") as fh:
        json.dump({
            "grasp_joints": grasp_joints,
            "grasp_flange_sdk_pose": grasp_pose,
            "tool_z_level": [float(v) for v in tool_z],
            "marker_pos": [float(v) for v in marker],
            "enter_distance_m": enter_distance,
        }, fh, indent=2)
    with open(ag.LAST_MARKER_PATH, "w", encoding="utf-8") as fh:
        json.dump([float(v) for v in marker], fh)
    print("saved grasp_pose.json and last_marker.json")
    print(f"marker_hint_m suggestion: {[round(float(v), 4) for v in marker]}")
finally:
    try:
        runtime.shutdown()
    except Exception:
        pass
