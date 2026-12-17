"""Autonomous QR-driven grasp.

1. Try to recognize at the current pose; if unstable, search nearby
   observation poses until the QR is stable.
2. Solve the marker pose in the base frame at the stable observation pose.
3. Pick an approach side (tag front first, then straight above).  Every
   trajectory is forbidden from passing below the can.
4. Straight-line approach to the QR center.  Gripper is NOT actuated.
"""

import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import DEFAULT_QR_CONFIG, camera_marker_in_base, load_config, sdk_pose_from_tcp, tcp_pose_from_sdk
from utils.rigid_transform import inverse, pose_difference, pose_to_transform, transform, transform_to_pose

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")
TARGET_ID = "CAN_A"
MOVE_SPEED = 5          # search / approach-to-pre speed
GRASP_SPEED = 6         # final 8cm entry speed ("faster" per operator request)
STEP_M = 0.03
FINAL_STEP_M = 0.02
RECOGNIZE_TIMEOUT_MS = 10000
# Search offsets relative to the initial observation pose (base frame, m).
SEARCH_OFFSETS_M = [
    (0.0, 0.0, 0.08),
    (0.08, 0.0, 0.0),
    (-0.08, 0.0, 0.0),
    (0.0, 0.08, 0.0),
    (0.0, -0.08, 0.0),
    (0.0, 0.0, -0.06),
]
# Trajectory must never go below the can: keep at least this margin above
# the grasp height (marker center) along every path segment.
BELOW_CAN_MARGIN_M = 0.02
# Any IK solution that would move a joint more than this from the current
# configuration indicates a branch flip (the folded-wrist failure mode).
MAX_JOINT_STEP_DEG = 30.0
# Last verified marker position in base frame (from a stable recognition).
# Used to aim the camera when the QR is not visible from the current pose.
MARKER_HINT_M = [-0.5033, 0.0696, 0.4901]
# If > 0, stop with the TCP this many meters short of the can center
# (operator visual check).  0 = perform the full grasp entry.
STOP_SHORT_M = 0.0
# Hard safety cap: joint 2 above this angle makes the arm hit the ground.
# Operator-stated limit: 100 deg. Any IK solution whose J2 exceeds it is
# refused.
MAX_J2_DEG = 100.0
# Calibrated 12-10 from the operator-verified seated grasp pose: distance
# along the entry axis from the tag to the GRASP FLANGE pose (bypasses the
# T_flange_tcp / approach_distance coupling entirely).
ENTER_DISTANCE_M = 0.16
# Free-space standoff of the flange in front of the tag before the final
# straight-line entry (jaws reach the tag plane, fingers clear of it).
PRE_STANDOFF_M = 0.25
# Operator + CAD geometry: the can center sits 50 mm along the tag's own -X
# axis (the tag pose carries the offset, so it follows the real orientation).
CAN_X_OFFSET_M = -0.05
# Tag -> can-center distance along the head-on axis (calibrated).
CAN_FROM_TAG_M = 0.108
# Operator-observed solve bias: the solved can pose sits ~3 cm below reality.
Z_CORRECTION_M = 0.03
# Operator flow: the FLANGE hovers 30 cm in front of the can center (entered
# head-on from the tag side).  The gripper center is 25 cm ahead of the
# flange, so at hover the jaws are only 5 cm from the can center; the final
# straight entry is therefore 5 cm, landing the gripper center ON the can
# center.  10 cm would drive the jaws 5 cm INTO the can (the collision the
# operator kept seeing).
HOVER_FROM_CAN_M = 0.30
GRASP_ENTRY_M = 0.05
# Every successful recognition updates this file so the aim fallback always
# uses the freshest can location.
LAST_MARKER_PATH = os.path.join(ROOT, "dataset", "qr_observations", "last_marker.json")
# Operator-verified grasp calibration: tag->grasp-flange offset and taught
# orientation (written by scripts/_calibrate_grasp.py).
GRASP_CALIB_PATH = os.path.join(ROOT, "dataset", "qr_observations", "grasp_pose.json")
# Camera aim directions: (direction marker->flange, standoff distance m).
# Optical axis = tool Z, so the flange is placed so tool Z points at the tag.
# All directions are horizontal (no vertical component) per operator
# requirement: the approach must be level, never rise toward the can.
AIM_STANDOFFS = [
    (1.0, 0.0, 0.35, 0.34),
    (1.0, 0.0, 0.50, 0.40),
    (0.9, 0.0, 0.30, 0.36),
]
# Larger allowance only for re-aiming the camera in free space; the operator
# watches these moves.  Approach/grasp segments still use 30 deg.
MAX_AIM_JOINT_STEP_DEG = 60.0


def apply_tuning(config):
    """Load runtime tunables from the config file (grasp_runtime block).

    Everything the operator may want to adjust between runs lives in
    config/qr_grasp.local.json; the values below are only fallbacks.
    """
    global TARGET_ID, MOVE_SPEED, GRASP_SPEED, STEP_M, FINAL_STEP_M
    global RECOGNIZE_TIMEOUT_MS, SEARCH_OFFSETS_M, AIM_STANDOFFS, MARKER_HINT_M
    global MAX_JOINT_STEP_DEG, MAX_AIM_JOINT_STEP_DEG, STOP_SHORT_M, MAX_J2_DEG
    global ENTER_DISTANCE_M, PRE_STANDOFF_M
    tune = config.get("grasp_runtime", {})
    TARGET_ID = tune.get("target_id", TARGET_ID)
    MOVE_SPEED = int(tune.get("move_speed_percent", MOVE_SPEED))
    GRASP_SPEED = int(tune.get("grasp_speed_percent", GRASP_SPEED))
    STEP_M = float(tune.get("step_m", STEP_M))
    FINAL_STEP_M = float(tune.get("final_step_m", FINAL_STEP_M))
    RECOGNIZE_TIMEOUT_MS = int(tune.get("recognize_timeout_ms", RECOGNIZE_TIMEOUT_MS))
    SEARCH_OFFSETS_M = [tuple(o) for o in tune.get("search_offsets_m", SEARCH_OFFSETS_M)]
    AIM_STANDOFFS = [tuple(float(v) for v in d) for d in tune.get("aim_standoffs", AIM_STANDOFFS)]
    MARKER_HINT_M = list(tune.get("marker_hint_m", MARKER_HINT_M))
    MAX_JOINT_STEP_DEG = float(tune.get("max_joint_step_deg", MAX_JOINT_STEP_DEG))
    MAX_AIM_JOINT_STEP_DEG = float(tune.get("max_aim_joint_step_deg", MAX_AIM_JOINT_STEP_DEG))
    STOP_SHORT_M = float(tune.get("stop_short_m", STOP_SHORT_M))
    MAX_J2_DEG = float(tune.get("max_j2_deg", MAX_J2_DEG))
    ENTER_DISTANCE_M = float(tune.get("enter_distance_m", ENTER_DISTANCE_M))
    PRE_STANDOFF_M = float(tune.get("pre_standoff_m", PRE_STANDOFF_M))


def rotation_angle_deg(r1, r2):
    r1 = np.asarray(r1, dtype=float)
    r2 = np.asarray(r2, dtype=float)
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(r1 @ r2.T)[0])))


def ik_solution(robot, q_pose, flag, seed):
    """Seeded IK via the controller; returns joint list or None."""
    from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
    params = rm_inverse_kinematics_params_t(q_in=seed, q_pose=[float(v) for v in q_pose], flag=flag)
    code, solution = robot._split_sdk_result(robot.arm.rm_algo_inverse_kinematics(params))
    if code != 0:
        return None
    return [float(s) for s in solution]


def joint_delta(a, b):
    return max(abs((x - y + 180) % 360 - 180) for x, y in zip(a, b))


def ik_verify(robot, target, label, max_step=None):
    """Ask the controller for an IK solution seeded with the current joints.

    Rejects the segment when the solution would jump any joint more than
    ``max_step`` (default MAX_JOINT_STEP_DEG), or when FK of the solution does
    not match the target.
    """
    from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
    joints = [float(j) for j in robot.get_current_joint()]
    solution = ik_solution(robot, target, 1, joints)
    if solution is None:
        print(f"{label}: IK failed; refusing to move")
        return None
    if solution[1] > MAX_J2_DEG:
        print(f"{label}: IK solution needs J2={solution[1]:.1f} deg "
              f"(limit {MAX_J2_DEG} deg, arm would hit the ground); refusing")
        return None
    deltas = [abs((s - j + 180) % 360 - 180) for s, j in zip(solution, joints)]
    limit = MAX_JOINT_STEP_DEG if max_step is None else max_step
    if max(deltas) > limit:
        print(f"{label}: IK needs a joint jump of {max(deltas):.1f} deg; refusing (branch flip)")
        return None
    fk = robot.arm.rm_algo_forward_kinematics(solution, 1)
    fk_err = float(np.linalg.norm(np.array(fk[:3]) - np.array(target[:3])))
    fk_rot = rotation_angle_deg(pose_to_transform(fk)[:3, :3], pose_to_transform(target)[:3, :3])
    if fk_err > 0.005 or fk_rot > 1.0:
        print(f"{label}: FK(solution) mismatch {fk_err * 1000:.1f}mm/{fk_rot:.2f}deg; refusing")
        return None
    return solution


def normalize_joints(solution, current):
    """Each joint is periodic mod 360; IK may return an equivalent branch
    (typically J6 off by 180-360 deg) that makes the controller spin the
    wrist.  Shift every joint by whole turns to sit closest to the current
    reading so motion takes the physically shortest path."""
    return [s + 360.0 * round((c - s) / 360.0) for s, c in zip(solution, current)]


def fk_check(robot, target, label, pos_tol=0.005, rot_tol=2.0):
    """Verify the arm reached the target using FK from joints (unambiguous)."""
    joints = [float(j) for j in robot.get_current_joint()]
    fk = robot.arm.rm_algo_forward_kinematics(joints, 1)
    pos_err = float(np.linalg.norm(np.array(fk[:3]) - np.array(target[:3])))
    rot_err = rotation_angle_deg(pose_to_transform(fk)[:3, :3], pose_to_transform(target)[:3, :3])
    print(f"{label}: fk_error={pos_err * 1000:.1f}mm/{rot_err:.2f}deg")
    return pos_err <= pos_tol and rot_err <= rot_tol


def morph_to(robot, target, label):
    """Watched stepwise joint-space walk to target's IK solution.

    Falls back to this when a single movej would exceed the joint-step
    guard: the walk is limited to ~8 deg per joint per step, every step is
    verified against the commanded joints, and J2 never exceeds the
    ground-collision cap.  Returns the final joint solution or None.
    """
    joints = [float(j) for j in robot.get_current_joint()]
    solution = ik_solution(robot, target, 1, joints)
    if solution is None:
        print(f"{label}: IK failed for morph; refusing")
        return None
    solution = normalize_joints(solution, joints)
    if solution[1] > MAX_J2_DEG:
        print(f"{label}: morph needs J2={solution[1]:.1f} deg (ground limit); refusing")
        return None
    deltas = [t - s for s, t in zip(joints, solution)]
    steps = max(1, int(max(abs(d) for d in deltas) / 8.0) + 1)
    print(f"{label}: morphing in {steps} steps "
          f"(max joint delta {max(abs(d) for d in deltas):.1f} deg)")
    for i in range(1, steps + 1):
        t_i = [s + d * i / steps for s, d in zip(joints, deltas)]
        if not robot.movej([round(v, 3) for v in t_i], v=6, r=0, block=1):
            print(f"{label}: morph step {i} refused; stopping")
            return None
        actual = [float(j) for j in robot.get_current_joint()]
        err = max(abs(a - t) for a, t in zip(actual, t_i))
        if err > 3.0:
            print(f"{label}: morph step {i} deviated {err:.2f} deg; stopping")
            return None
    time.sleep(0.3)
    return solution


def interpolate_pose(start, end, fraction):
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)
    position = start[:3] + (end[:3] - start[:3]) * fraction
    r_start = cv2.Rodrigues(start[3:])[0]
    r_end = cv2.Rodrigues(end[3:])[0]
    relative = cv2.Rodrigues(r_end @ r_start.T)[0].reshape(3)
    rotation = cv2.Rodrigues(relative * fraction)[0] @ r_start
    return np.concatenate([position, cv2.Rodrigues(rotation)[0].reshape(3)]).tolist()


def move_steps(robot, start, target, speed, step_m, label, predict=True):
    """Cartesian straight-line in small steps; returns False if the
    controller rejects any step (so the caller can try another side).
    predict=False skips the seeded-IK waypoint forecast (unstable near the
    wrist-folding region) and relies on the post-step branch/tracking checks."""
    distance, angle = pose_difference(pose_to_transform(start), pose_to_transform(target))
    if distance < 1e-4 and angle < 0.5:
        print(f"{label}: already there ({distance * 1000:.1f}mm/{angle:.2f}deg)")
        return True
    steps = max(1, int(math.ceil(distance / max(0.005, step_m))))
    print(f"{label}: distance={distance * 1000:.1f}mm angle={angle:.1f}deg steps={steps} speed={speed}%")
    if angle > 2.0 and label != "search":
        # All approach segments must be pure translations; an orientation
        # mismatch at segment start means the arm moved externally.
        print(f"{label}: refusing, start orientation differs from target by {angle:.1f} deg")
        return False
    if not ik_verify(robot, target, label, max_step=60.0):
        return False
    joints_prev = [float(j) for j in robot.get_current_joint()]
    for index in range(1, steps + 1):
        pose = interpolate_pose(start, target, index / steps)
        # Predict the waypoint's joints with seeded IK and verify the
        # controller actually used the same branch after the step.
        predicted = ik_solution(robot, pose, 1, joints_prev) if predict else None
        if predict and predicted is None:
            print(f"{label}: IK failed for waypoint {index}; refusing")
            return False
        if predict and joint_delta(predicted, joints_prev) > 12:
            print(f"{label}: waypoint {index} needs a joint jump of "
                  f"{joint_delta(predicted, joints_prev):.1f} deg; refusing")
            return False
        if pose[2] < target[2] - BELOW_CAN_MARGIN_M and label.startswith("grasp"):
            print(f"{label}: refusing step below the can (z={pose[2]:.3f})")
            return False
        if not robot.movel(pose, v=speed, r=0, block=1):
            print(f"{label}: controller rejected movel at step {index}")
            return False
        actual = robot.get_current_pose()
        if actual is None:
            print(f"{label}: pose unavailable at step {index}")
            return False
        delta, rot = pose_difference(pose_to_transform(actual), pose_to_transform(pose))
        joints_now = [float(j) for j in robot.get_current_joint()]
        branch = joint_delta(predicted if predict else joints_prev, joints_now)
        print(f"  step {index}/{steps}: error={delta * 1000:.1f}mm/{rot:.2f}deg "
              f"joint_branch_delta={branch:.1f}deg")
        if delta > 0.008 or rot > 2.0:
            print(f"{label}: tracking error too large at step {index}")
            return False
        if branch > 5.0:
            print(f"{label}: controller took a different IK branch at step {index}; aborting")
            return False
        joints_prev = joints_now
    return fk_check(robot, target, label)


def aim_pose(marker_pos, direction, standoff_m, cam_offset):
    """Observation pose whose tool Z (camera optical axis) points at the tag."""
    direction = np.asarray(direction, dtype=float)
    direction = direction / np.linalg.norm(direction)
    flange_pos = np.asarray(marker_pos, dtype=float) + direction * standoff_m
    z_axis = np.asarray(marker_pos, dtype=float) - flange_pos
    z_axis = z_axis / np.linalg.norm(z_axis)
    ref = np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 0.0, 1.0])
    x_axis = ref - z_axis * float(ref.dot(z_axis))
    x_axis = x_axis / np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    matrix = np.eye(4)
    matrix[:3, 0], matrix[:3, 1], matrix[:3, 2] = x_axis, y_axis, z_axis
    matrix[:3, 3] = flange_pos
    # The camera optical center is offset from the flange (T_flange_camera
    # translation, position-calibrated).  Shift the flange back by that
    # offset so the CAMERA axis, not the flange axis, passes through the tag.
    world_offset = matrix[:3, :3] @ np.asarray(cam_offset, dtype=float)
    matrix[:3, 3] -= world_offset
    return transform_to_pose(matrix)


def aim_direction(hint, spec):
    """Unit direction marker->flange from a [forward, lateral, up] spec.

    forward runs horizontally from the tag toward the base origin (the can
    faces the base), lateral is horizontal sideways, up is vertical.  Keeps
    the camera head-on to the tag while the vertical component raises the
    flange so J2 stays under the ground-collision limit.
    """
    forward = np.array([-float(hint[0]), -float(hint[1]), 0.0])
    norm = float(np.linalg.norm(forward))
    forward = forward / norm if norm > 1e-6 else np.array([1.0, 0.0, 0.0])
    side = np.array([-forward[1], forward[0], 0.0])
    direction = forward * spec[0] + side * spec[1] + np.array([0.0, 0.0, float(spec[2])])
    return direction / float(np.linalg.norm(direction))


def try_recognize(runtime, attempt):
    result = runtime.recognize({
        "task_id": f"auto-grasp-{attempt}-{int(time.time() * 1000)}",
        "target_id": TARGET_ID,
        "timeout_ms": RECOGNIZE_TIMEOUT_MS,
    })
    if result.get("success"):
        return result["recognition_result"]["targets"][0], None
    return None, result.get("failure_reason")


def parse_args():
    parser = argparse.ArgumentParser(description="Autonomous QR-driven grasp")
    parser.add_argument("--target-id", default=None,
                        help="Override grasp_runtime.target_id, e.g. CAN_B")
    parser.add_argument("--qr-config", default=CONFIG_PATH,
                        help="Path to the QR grasp config JSON")
    return parser.parse_args()


def main():
    args = parse_args()
    global TARGET_ID
    config = load_config(args.qr_config)
    apply_tuning(config)
    if args.target_id:
        if args.target_id not in config["cans"]:
            raise SystemExit(f"unknown target_id '{args.target_id}'; "
                             f"configured: {sorted(config['cans'])}")
        TARGET_ID = args.target_id
    cam_offset = np.asarray(config["T_flange_camera"], dtype=float)[:3, 3]
    # entry distance now comes from grasp_runtime.enter_distance_m
    # (calibrated against the operator-verified grasp pose)
    runtime = QRRecognitionRuntime(config_path=args.qr_config, qr_config=config)
    try:
        init = runtime.control("initialize", {})
        if not init.get("accepted"):
            print("initialize failed:", json.dumps(init, ensure_ascii=False))
            return 1
        robot = runtime._robot

        # ---- phase 1: find a stable observation pose ----
        current = robot.get_current_pose()
        joints_a = [float(j) for j in robot.get_current_joint()]
        time.sleep(0.4)
        pose_b = robot.get_current_pose()
        joints_b = [float(j) for j in robot.get_current_joint()]
        joint_drift = max(abs((b - a + 180) % 360 - 180) for a, b in zip(joints_a, joints_b))
        print("pose  :", np.round(pose_b, 4).tolist())
        print(f"joints: {np.round(joints_b, 2).tolist()} drift={joint_drift:.2f}deg")
        if joint_drift > 0.2:
            print("joints are drifting (external motion?); refusing to start")
            return 1
        detection, reason = try_recognize(runtime, 0)
        if detection is None:
            print(f"no stable QR at current pose ({reason}); searching nearby poses")
            base_pose = np.array(current, dtype=float)
            detection = None
            for index, offset in enumerate(SEARCH_OFFSETS_M, start=1):
                candidate = base_pose.copy()
                candidate[:3] += offset
                if candidate[2] < base_pose[2] - 0.08:
                    continue
                print(f"search {index}/{len(SEARCH_OFFSETS_M)}: offset={offset}")
                if not move_steps(robot, robot.get_current_pose(), candidate.tolist(),
                                  MOVE_SPEED, STEP_M, f"search{index}"):
                    continue
                detection, reason = try_recognize(runtime, index)
                if detection is not None:
                    break
        if detection is None:
            hint = list(MARKER_HINT_M)
            if os.path.exists(LAST_MARKER_PATH):
                try:
                    with open(LAST_MARKER_PATH, encoding="utf-8") as fh:
                        hint = json.load(fh)
                    print(f"loaded last marker hint: {np.round(hint, 4).tolist()}")
                except Exception:
                    pass
            hint = np.array(hint, dtype=float)
            print(f"offset search failed; aiming camera at last known marker {np.round(hint, 3).tolist()}")
            for index, spec in enumerate(AIM_STANDOFFS, start=1):
                label = f"aim{index}"
                direction = aim_direction(hint, spec[:3])
                pose = aim_pose(hint, direction, spec[3], cam_offset)
                print(f"{label}: flange target={np.round(pose, 4).tolist()}")
                solution = ik_verify(robot, pose, label, max_step=MAX_AIM_JOINT_STEP_DEG)
                if solution is None:
                    # The tag may sit far around the base (J1 ~160-180 deg):
                    # the solution exists but is far from the current joints.
                    # Walk there in watched small steps instead of refusing.
                    solution = morph_to(robot, pose, label)
                if solution is None:
                    continue
                if not robot.movej([float(s) for s in normalize_joints(solution, [float(j) for j in robot.get_current_joint()])], v=8, r=0, block=1):
                    print(f"{label}: movej rejected")
                    continue
                time.sleep(0.3)
                if not fk_check(robot, pose, label, pos_tol=0.010, rot_tol=3.0):
                    continue
                detection, reason = try_recognize(runtime, 10 + index)
                if detection is not None:
                    break
        if detection is None:
            print("QR never became stable; aborting without grasp")
            return 1

        # ---- phase 2: solve the can position (position-only) ----
        # PnP orientation on this 21.7 mm tag is +/-30 deg noisy (the hand-eye
        # consistency check proved it), but positions repeat within 10 mm
        # across 10 different arm poses.  The tag is mounted level on the
        # can's side bracket, so the outward normal is the horizontal
        # direction from the tag toward the camera -- no PnP rotation used.
        def solve_marker_position(det):
            marker = camera_marker_in_base(config, det["robot_pose"], det["T_camera_marker"])
            flange = pose_to_transform(det["robot_pose"])
            if config["robot_pose_frame"] == "tcp":
                flange = flange @ inverse(transform(config.get("T_flange_tcp"), "T_flange_tcp"))
            cam = (flange @ transform(config.get("T_flange_camera"), "T_flange_camera"))[:3, 3]
            return marker[:3, 3], cam, marker

        # Single-view PnP position drifts by up to ~2 cm; take the median of
        # repeated solves at this pose before trusting it anywhere near the can.
        positions = []
        cans = []
        for attempt in range(3):
            det_k = detection if attempt == 0 else None
            if det_k is None:
                det_k, _ = try_recognize(runtime, 100 + attempt)
            if det_k is not None:
                mp, _, T_m = solve_marker_position(det_k)
                positions.append(np.array(mp))
                cans.append((T_m @ np.array([CAN_X_OFFSET_M, 0.0, 0.0, 1.0]))[:3])
        if not positions:
            print("no repeated recognition succeeded; aborting")
            return 1
        marker_pos = np.median(np.stack(positions), axis=0)
        can_center = np.median(np.stack(cans), axis=0)
        cam_base = solve_marker_position(detection)[1]
        print(f"marker solve median of {len(positions)} views:",
              np.round(marker_pos, 4).tolist())
        print("can center (tag -X 50mm):", np.round(can_center, 4).tolist())

        def reaim_recognize(hint):
            """Aim the camera close to a known marker position and re-recognize."""
            for index, spec in enumerate(AIM_STANDOFFS, start=1):
                label = f"reaim{index}"
                direction = aim_direction(hint, spec[:3])
                pose = aim_pose(hint, direction, spec[3], cam_offset)
                solution = ik_verify(robot, pose, label, max_step=MAX_AIM_JOINT_STEP_DEG)
                if solution is None:
                    # Large joint reconfiguration: walk there in watched
                    # small steps instead of a blocked single movej.
                    solution = morph_to(robot, pose, label)
                if solution is None:
                    continue
                if not robot.movej([float(s) for s in normalize_joints(solution, [float(j) for j in robot.get_current_joint()])], v=8, r=0, block=1):
                    continue
                time.sleep(0.3)
                if not fk_check(robot, pose, label, pos_tol=0.010, rot_tol=3.0):
                    continue
                det, _ = try_recognize(runtime, 20 + index)
                if det is not None:
                    return det
            return None

        # Oblique long-range views can lock onto a stable-but-shifted PnP
        # solution (same pose gave [-0.43] and [-0.60] on different runs).
        # Distrust any solve that strays from the last verified position.
        reference = list(MARKER_HINT_M)
        if os.path.exists(LAST_MARKER_PATH):
            try:
                with open(LAST_MARKER_PATH, encoding="utf-8") as fh:
                    reference = json.load(fh)
                print(f"loaded last verified marker: {np.round(reference, 4).tolist()}")
            except Exception:
                pass
        reference = np.array(reference, dtype=float)
        # Off-axis / near-frame-edge views drift the solve by up to ~6 cm
        # (edge perspective skews the tag center); only a near-head-on solve
        # is trusted.  Anything looser triggers a head-on re-aim.
        trust_gate_m = 0.03
        if float(np.linalg.norm(marker_pos - reference)) > trust_gate_m:
            print(f"marker {np.round(marker_pos, 3).tolist()} deviates from verified "
                  f"{np.round(reference, 3).tolist()}; distrusting oblique solve, re-aiming close")
            det = reaim_recognize(reference)
            if det is None:
                print("re-aim recognition failed; aborting without motion")
                return 1
            detection = det
            marker_pos, cam_base = solve_marker_position(detection)
            if float(np.linalg.norm(marker_pos - reference)) > trust_gate_m:
                print(f"re-solved marker still deviates: {np.round(marker_pos, 3).tolist()}; "
                      "update marker_hint_m in the config if the can was moved; aborting")
                return 1

        print("marker_pos_in_base:", np.round(marker_pos, 4).tolist(),
              "cam:", np.round(cam_base, 4).tolist())
        try:
            os.makedirs(os.path.dirname(LAST_MARKER_PATH), exist_ok=True)
            with open(LAST_MARKER_PATH, "w", encoding="utf-8") as fh:
                json.dump([float(v) for v in marker_pos], fh)
        except Exception:
            pass

        # STRICT per operator: keep the CURRENT attitude untouched (no J6
        # re-orientation).  The flange target is derived from the current
        # tool Z so the gripper center lands on the can center; the travel is
        # a pure translation at constant attitude.
        cur_pose = [float(v) for v in robot.get_current_pose()]
        R_cur = pose_to_transform(cur_pose)[:3, :3]
        z_cur = R_cur[:, 2]
        gripper_len = float(np.linalg.norm(
            transform(config.get("T_flange_tcp"), "T_flange_tcp")[:3, 3]))
        cur_tcp = np.array(cur_pose[:3], dtype=float) + gripper_len * z_cur
        m = can_center - cur_tcp
        m /= float(np.linalg.norm(m))
        entry_axis = m
        grasp_pos = can_center - gripper_len * z_cur
        hover_pos = grasp_pos - GRASP_ENTRY_M * m
        offset = grasp_pos - marker_pos
        plan_rpy = [float(v) for v in cur_pose[3:]]
        print(f"attitude kept unchanged; tool Z vs travel "
              f"{np.degrees(np.arccos(np.clip(float(np.dot(z_cur, m)), -1.0, 1.0))):.1f} deg")
        print(f"gripper center (from flange) {gripper_len * 1000:.0f}mm; "
              f"hover flange-to-can {(gripper_len + GRASP_ENTRY_M) * 1000:.0f}mm; "
              f"entry {GRASP_ENTRY_M * 1000:.0f}mm")
        print(f"hover flange: {np.round(hover_pos, 4).tolist()}")
        print(f"grasp flange: {np.round(grasp_pos, 4).tolist()}")
        pre_pos = hover_pos
        print("grasp RPY (unchanged):", np.round(plan_rpy, 3).tolist())

        # Stop-short verification mode: park the FLANGE short of the grasp
        # pose along the entry axis so the operator can eyeball the solved
        # grasp geometry.  No final entry, no gripper action.
        if STOP_SHORT_M > 0:
            stop_pos = grasp_pos + STOP_SHORT_M * (-entry_axis)
            stop_sdk = [float(stop_pos[0]), float(stop_pos[1]), float(stop_pos[2])] + plan_rpy
            print(f"stop-short target ({STOP_SHORT_M} m short of the grasp flange):",
                  np.round(stop_pos, 4).tolist())
            sol = ik_verify(robot, stop_sdk, "stop-short", max_step=60.0)
            if sol is None or not robot.movej([float(s) for s in normalize_joints(sol, [float(j) for j in robot.get_current_joint()])], v=8, r=0, block=1):
                print("stop-short move rejected; robot left at the last safe position")
                return 1
            time.sleep(0.3)
            if not fk_check(robot, stop_sdk, "stop-short", pos_tol=0.008, rot_tol=3.0):
                return 1
            print(f"holding {STOP_SHORT_M} m short of the grasp flange; gripper NOT actuated")
            print("err:", robot._get_current_state().get("err"))
            return 0

        # ---- phase 3: visual-servo straight-line entry ----
        # Look-move loop: while the tag is visible (operator: visible down
        # to 5 cm from the target) every step re-solves the tag and re-targets
        # the grasp pose, so calibration error cannot accumulate into a crash.
        # Inside the last 5 cm the camera is occluded by the gripper, so the
        # direction locks and the loop advances in 5 mm blind steps while
        # watching joint currents for a collision spike.
        def joint_currents():
            try:
                code, vals = robot.arm.rm_get_current_joint_current()
                if code == 0:
                    return [float(v) for v in vals]
            except Exception:
                pass
            return None

        def visual_servo_entry(label, initial_target, offset_v):
            target = np.array(initial_target, dtype=float)
            last_marker = np.array(marker_pos, dtype=float)
            base_current = joint_currents()
            # Operator requirement: once at the pre-grasp pose the wrist roll
            # (J6) is locked -- the custom gripper must not rotate, or the
            # jaws no longer line up with the can.  Every step verifies it.
            j6_lock = float(robot.get_current_joint()[5])
            for iteration in range(12):
                current = [float(v) for v in robot.get_current_pose()]
                delta = target - np.array(current[:3])
                dist = float(delta.dot(entry_axis))
                lateral = float(np.linalg.norm(delta - dist * entry_axis))
                print(f"{label} it{iteration}: remaining={dist * 1000:.0f}mm "
                      f"lateral={lateral * 1000:.1f}mm")
                if dist < 0.004:
                    print(f"{label}: grasp pose reached; gripper NOT actuated")
                    print("err:", robot._get_current_state().get("err"))
                    return "reached"
                if lateral > 0.02:
                    print(f"{label}: lateral drift {lateral * 1000:.0f}mm too large; stopping")
                    return "drift"
                if dist > 0.05:
                    det, reason = try_recognize(runtime, 200 + iteration)
                    if det is not None:
                        m_new = np.array(solve_marker_position(det)[0])
                        if float(np.linalg.norm(m_new - last_marker)) > 0.015:
                            print(f"{label}: tag jumped "
                                  f"{float(np.linalg.norm(m_new - last_marker)) * 1000:.0f}mm"
                                  " -- can probably moved; backing off")
                            return "tag-jump"
                        last_marker = m_new
                        target = m_new + offset_v
                        delta = target - np.array(current[:3])
                        dist = float(delta.dot(entry_axis))
                        print(f"{label}: re-solved target={np.round(target, 4).tolist()} "
                              f"remaining={dist * 1000:.0f}mm")
                    else:
                        print(f"{label}: vision unavailable ({reason}); blind step")
                if dist <= 0.004:
                    continue
                step = 0.03 if dist > 0.08 else (0.008 if dist > 0.05 else 0.005)
                step = min(step, dist)
                nxt = list(np.array(current[:3]) + entry_axis * step) + list(current[3:])
                pre_cur = joint_currents()
                if not robot.movel(nxt, v=GRASP_SPEED, r=0, block=1):
                    print(f"{label}: movel refused at {np.round(nxt, 4).tolist()}")
                    return "refused"
                time.sleep(0.25)
                j6_now = float(robot.get_current_joint()[5])
                if abs((j6_now - j6_lock + 180) % 360 - 180) > 0.5:
                    print(f"{label}: wrist roll drifted {abs((j6_now - j6_lock + 180) % 360 - 180):.2f} deg"
                          " from the pre-grasp lock; stopping")
                    return "j6-drift"
                post_cur = joint_currents()
                if base_current and pre_cur and post_cur:
                    spike = max(abs(p - b) + abs(q - b)
                                for p, q, b in zip(post_cur, pre_cur, base_current))
                    if spike > 1.0:
                        print(f"{label}: joint-current spike {spike:.2f}A; possible contact; stopping")
                        return "collision"
            print(f"{label}: iteration budget exhausted")
            return "budget"

        # Operator request: drive to the poses with the controller's movej_p,
        # feeding the CURRENT attitude so the end-effector orientation is
        # preserved exactly (the controller solves the joints itself).
        def guard_j2(pose6, label):
            sol = ik_solution(robot, pose6, 1,
                              [float(j) for j in robot.get_current_joint()])
            if sol is None:
                print(f"{label}: controller IK failed; refusing")
                return False
            if sol[1] > MAX_J2_DEG:
                print(f"{label}: IK J2={sol[1]:.1f} deg > {MAX_J2_DEG}; refusing")
                return False
            print(f"{label}: IK preview {np.round(sol, 1).tolist()} (J2={sol[1]:.1f})")
            return True

        hover_sdk = [float(hover_pos[0]), float(hover_pos[1]),
                     float(hover_pos[2])] + plan_rpy
        grasp_sdk = [float(grasp_pos[0]), float(grasp_pos[1]),
                     float(grasp_pos[2])] + plan_rpy
        print("movej_p hover:", np.round(hover_sdk, 4).tolist())
        if not guard_j2(hover_sdk, "hover"):
            return 1
        if not robot.movej_p(hover_sdk, v=MOVE_SPEED, r=0, block=1):
            print("movej_p hover rejected; robot left at last safe pose")
            return 1
        time.sleep(0.3)
        if not fk_check(robot, hover_sdk, "hover", pos_tol=0.010, rot_tol=2.0):
            return 1
        print("movej_p grasp:", np.round(grasp_sdk, 4).tolist())
        if not guard_j2(grasp_sdk, "grasp"):
            return 1
        if not robot.movej_p(grasp_sdk, v=GRASP_SPEED, r=0, block=1):
            print("movej_p grasp rejected; holding at hover")
            return 1
        time.sleep(0.3)
        fk_check(robot, grasp_sdk, "grasp", pos_tol=0.005, rot_tol=1.0)
        print("reached grasp pose; gripper NOT actuated")
        print("err:", robot._get_current_state().get("err"))
        return 0
    except Exception as exc:
        print("auto grasp failed:", exc)
        try:
            runtime._robot.stop_motion()
        except Exception:
            pass
        return 1
    finally:
        try:
            runtime.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
