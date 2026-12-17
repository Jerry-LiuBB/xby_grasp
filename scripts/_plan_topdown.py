"""Plan-only pass: recognize at the CURRENT pose, solve the can center, and
report every planned arm pose for the operator to review -- NO MOTION.

Approach per operator instruction (2026-12-10):
  1. recognize the tag at the current pose (fall back to other poses only
     if it fails -- those moves are NOT executed here),
  2. hover with the flange 30 cm above the can center (the gripper length
     is NOT part of that 30 cm; the jaws point straight down),
  3. descend vertically onto the can center (TCP at the can center, fingers
     seated in the top slots),
  4. the gripper axis must pass through the can center throughout.
Every planned pose is IK-checked (reach + J2 ground limit) without moving.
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
APPROACH_TO_CAN = 0.108  # calibrated tag -> can center, along the head-on axis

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
    time.sleep(0.4)
    start_pose = [float(v) for v in robot.get_current_pose()]
    start_joints = [float(j) for j in robot.get_current_joint()]
    print("== step 0: current pose (recognition stance) ==")
    print("joints:", np.round(start_joints, 2).tolist())
    print("flange:", np.round(start_pose, 4).tolist())

    # ---- recognize at the current pose only (no motion) ----
    positions = []
    for attempt in range(3):
        det, reason = ag.try_recognize(runtime, attempt)
        if det is None:
            print(f"recognition {attempt + 1}/3 failed ({reason})")
            continue
        marker = ag.camera_marker_in_base(config, det["robot_pose"], det["T_camera_marker"])
        positions.append(np.array(marker[:3, 3]))
        print(f"recognition {attempt + 1}/3: marker={np.round(positions[-1], 4).tolist()}")
    if not positions:
        print("tag not visible from the current pose (plan-only mode: no pose"
              " change executed).  Falling back to the last head-on solve in"
              " last_marker.json for this PLANNING pass only.")
        with open(ag.LAST_MARKER_PATH, encoding="utf-8") as fh:
            marker_pos = np.array(json.load(fh), dtype=float)
    else:
        marker_pos = np.median(np.stack(positions), axis=0)
    print(f"== marker used for planning: {np.round(marker_pos, 4).tolist()} ==")

    # ---- can center: tag + 0.108 m along the head-on-to-base axis ----
    normal_out = np.array([-marker_pos[0], -marker_pos[1], 0.0])
    normal_out /= float(np.linalg.norm(normal_out))
    direction_in = -normal_out
    # Operator observation (2026-12-10): the solved grasp pose sits ~3 cm
    # below the true can pose -- apply that correction in z.
    can_center = marker_pos + APPROACH_TO_CAN * direction_in + np.array([0.0, 0.0, 0.03])
    print("z correction +0.03 m applied (operator observation)")
    print(f"direction_in (tag->can): {np.round(direction_in, 4).tolist()}")
    print(f"== can center: {np.round(can_center, 4).tolist()} ==")

    # ---- top-down grasp orientation ----
    # Tool Z straight down; the jaw span (tool Y) keeps the same horizontal
    # heading as the level-entry grasp (perpendicular to tag->can).
    tool_z = np.array([0.0, 0.0, -1.0])
    jaw_span = np.cross(direction_in, np.array([0.0, 0.0, 1.0]))
    jaw_span /= float(np.linalg.norm(jaw_span))
    tool_x = np.cross(jaw_span, tool_z)
    rot = np.eye(4)
    rot[:3, 0], rot[:3, 1], rot[:3, 2] = tool_x, jaw_span, tool_z
    topdown_rpy = [float(v) for v in transform_to_pose(rot)[3:]]
    print(f"jaw span direction: {np.round(jaw_span, 4).tolist()}")
    print(f"== top-down RPY: {np.round(topdown_rpy, 4).tolist()} ==")

    seeds = [
        start_joints,
        [-27.24, 48.42, -130.34, 51.31, -28.67, -47.62],
        [-15.17, 82.71, -137.97, 0.0, -34.73, 0.0],
        [0.0, 60.0, -30.0, 0.0, -90.0, 0.0],
    ]

    def rpy_variants(rpy):
        """RPY inputs near +/-pi have equivalent representations; the SDK
        solver can choke on one and accept another.  Keep only variants whose
        rotation matrix matches the original."""
        R0 = pose_to_transform([0.0, 0.0, 0.0] + list(rpy))[:3, :3]
        out = []
        psi, theta, phi = rpy
        cands = [rpy,
                 [psi + 2 * np.pi, theta, phi], [psi - 2 * np.pi, theta, phi],
                 [psi, theta + 2 * np.pi, phi], [psi, theta - 2 * np.pi, phi],
                 [psi, theta, phi + 2 * np.pi], [psi, theta, phi - 2 * np.pi],
                 [psi + np.pi, np.pi - theta, phi + np.pi]]
        for c in cands:
            R = pose_to_transform([0.0, 0.0, 0.0] + list(c))[:3, :3]
            if float(np.abs(R0 - R).max()) < 1e-6:
                out.append(c)
        return out

    def check(label, flange_xyz, rpy):
        sdk = [float(flange_xyz[0]), float(flange_xyz[1]), float(flange_xyz[2])] + rpy
        best = None
        for rp in rpy_variants(rpy):
            pose_i = [float(flange_xyz[0]), float(flange_xyz[1]), float(flange_xyz[2])] + rp
            for seed in seeds:
                sol = ag.ik_solution(robot, pose_i, 1, seed)
                if sol is None:
                    continue
                fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
                err = float(np.linalg.norm(np.array(fk[:3]) - np.array(pose_i[:3])))
                if err < 0.005 and (best is None or err < best[2]):
                    best = (sol, seed, err)
        if best is None:
            print(f"{label}: IK FAILED from all seeds/variants (likely out of reach)")
            return None
        sol, seed_used, err = best
        j2 = sol[1]
        delta = ag.joint_delta(sol, start_joints)
        status = "OK" if (j2 <= ag.MAX_J2_DEG and err < 0.005) else "PROBLEM"
        print(f"{label}: flange={np.round(sdk[:3], 4).tolist()} rpy={np.round(sdk[3:], 3).tolist()}")
        print(f"    joints={np.round(sol, 2).tolist()}  J2={j2:.1f} deg  "
              f"max_joint_step_from_start={delta:.1f} deg  fk_err={err * 1000:.1f}mm  [{status}]")
        return sol

    def rpy_for_axis(tool_z_axis, jaw_span_h):
        """Tool Z along the approach axis; jaw span (tool Y) keeps its
        horizontal heading; tool X = Y x Z."""
        jw = np.array([jaw_span_h[0], jaw_span_h[1], 0.0])
        jw /= float(np.linalg.norm(jw))
        tx = np.cross(jw, tool_z_axis)
        rot = np.eye(4)
        rot[:3, 0], rot[:3, 1], rot[:3, 2] = tx, jw, tool_z_axis
        return [float(v) for v in transform_to_pose(rot)[3:]]

    # ---- reach self-test: how high can the flange get with tool Z down ----
    print("\n== reach self-test (tool Z straight down, unrelated to the can) ==")
    for z in (0.85, 0.80, 0.75, 0.70, 0.65, 0.60):
        check(f"reach z={z:.2f}", np.array([0.30, 0.0, z]),
              [-np.pi, 0.0, 0.0])

    # ---- step 1: hover -- flange 30 cm above the can center ----
    hover = can_center + np.array([0.0, 0.0, 0.30])
    print("\n== option A: strict top-down, flange 30 cm above the can center ==")
    tcp_hover = hover + np.array([0.0, 0.0, -0.268])
    print(f"    TCP (gripper center) at {np.round(tcp_hover, 4).tolist()} "
          f"= {0.30 - 0.268:.3f} m above the can center")
    print(f"    can-center radius = {float(np.hypot(can_center[0], can_center[1])):.3f} m"
          " -- the flange must reach exactly above the can (arm reach ~0.63 m)")
    check("A/hover", hover, topdown_rpy)
    check("A/grasp(TCP at can center)", can_center + np.array([0.0, 0.0, 0.268]), topdown_rpy)

    # ---- option B: steep oblique overhead (60 deg from vertical) ----
    # The flange stays within reach while the gripper axis still passes
    # through the can center from above-front.
    axis_b = 0.8660 * (-direction_in) + np.array([0.0, 0.0, -0.5])
    axis_b /= float(np.linalg.norm(axis_b))
    rpy_b = rpy_for_axis(axis_b, jaw_span)
    hover_b = can_center - 0.35 * axis_b
    grasp_b = can_center - 0.268 * axis_b
    print("\n== option B: steep oblique overhead (60 deg from vertical),"
          " axis through the can center ==")
    print(f"    approach axis: {np.round(axis_b, 4).tolist()}  RPY: {np.round(rpy_b, 3).tolist()}")
    print(f"    hover flange (0.35 m back along the axis; jaws ~0.08 m short of the can center):")
    check("B/hover", hover_b, rpy_b)
    print(f"    grasp flange (TCP at the can center):")
    check("B/grasp", grasp_b, rpy_b)
    print(f"    descent B: hover -> grasp = {float(np.linalg.norm(grasp_b - hover_b)) * 1000:.0f} mm"
          " straight along the axis")
finally:
    try:
        runtime.shutdown()
    except Exception:
        pass
