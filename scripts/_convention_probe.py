"""Empirical coordinate-convention probe.

From the CURRENT pose, make small controlled motions and compare commanded
vs observed changes to pin down the relationships between:

  1. commanded base-frame translations vs pose-readback position  (base frame)
  2. commanded rotations (given to IK as QUATERNIONS, so no euler convention
     ambiguity) vs pose-readback euler angles  (controller euler convention)

All verification uses FK from joints, which has no convention ambiguity.
"""

import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_to_transform

MIN_FLANGE_Z = 0.20
STEP_M = 0.03
ROT_DEG = 5.0
MAX_JOINT_STEP_DEG = 25.0
SPEED = 4


def matrix_to_quat(R):
    """Rotation matrix -> quaternion [w, x, y, z] (Shepperd's method)."""
    R = np.asarray(R, dtype=float)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def rot_angle_deg(M1, M2):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(np.asarray(M1) @ np.asarray(M2).T)[0])))


def euler_candidates(rpy):
    """All 12 plausible euler conventions applied to (rx, ry, rz)."""
    def rz(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def ry(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def rx(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    fns = {"x": rx, "y": ry, "z": rz}
    result = {}
    for order in ("xyz", "zyx", "zxy", "yxz", "yzx", "xzy"):
        # intrinsic (moving axes): matrices multiply left to right
        m_in = fns[order[0]](rpy[0])
        for axis, value in zip(order[1:], rpy[1:]):
            m_in = m_in @ fns[axis](value)
        # extrinsic (fixed axes): same matrices, reversed multiplication
        m_ex = fns[order[2]](rpy[2])
        for axis, value in zip(order[1::-1], rpy[1::-1]):
            m_ex = m_ex @ fns[axis](value)
        result[f"intrinsic_{order}"] = m_in
        result[f"extrinsic_{order}"] = m_ex
    return result


def fk_of(robot, joints):
    value = robot.arm.rm_algo_forward_kinematics([float(j) for j in joints], 1)
    return np.array(value[:6], dtype=float)


def ik_joints(robot, q_pose, flag, seed):
    from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
    params = rm_inverse_kinematics_params_t(q_in=seed, q_pose=[float(v) for v in q_pose], flag=flag)
    code, solution = robot._split_sdk_result(robot.arm.rm_algo_inverse_kinematics(params))
    return code, [float(s) for s in solution]


def joint_delta(a, b):
    return max(abs((x - y + 180) % 360 - 180) for x, y in zip(a, b))


def go_joint(robot, joints, label):
    if not robot.movej([float(j) for j in joints], v=SPEED, r=0, block=1):
        print(f"  {label}: movej rejected")
        return False
    time.sleep(0.3)
    return True


def main():
    robot = RealManRobot()
    if not robot.connect():
        print("connect failed")
        return 1
    try:
        home_pose = robot.get_current_pose()
        home_joints = [float(j) for j in robot.get_current_joint()]
        time.sleep(0.3)
        fk = fk_of(robot, home_joints)
        print("home pose :", np.round(home_pose, 4).tolist())
        print("home fk   :", np.round(fk, 4).tolist())
        print("home joints:", np.round(home_joints, 2).tolist())

        # ---- part 1: base-frame translation probes ----
        print("\n--- translation probes (commanded base-frame delta vs observed) ---")
        for name, delta in [("+X", [STEP_M, 0, 0]), ("-X", [-STEP_M, 0, 0]),
                            ("+Y", [0, STEP_M, 0]), ("-Y", [0, -STEP_M, 0]),
                            ("+Z", [0, 0, STEP_M]), ("-Z", [0, 0, -STEP_M])]:
            target = list(home_pose)
            target[:3] = (np.array(home_pose[:3]) + np.array(delta)).tolist()
            if target[2] < MIN_FLANGE_Z:
                print(f"  {name}: skipped (would go below z={MIN_FLANGE_Z})")
                continue
            code, sol = ik_joints(robot, target, 1, home_joints)
            if code != 0 or joint_delta(sol, home_joints) > MAX_JOINT_STEP_DEG:
                print(f"  {name}: IK refused (code={code}, jump={joint_delta(sol, home_joints) if code == 0 else 'n/a'}deg)")
                continue
            if not go_joint(robot, sol, name):
                continue
            obs = robot.get_current_pose()
            observed = np.array(obs[:3]) - np.array(home_pose[:3])
            print(f"  {name}: commanded={delta}  observed={np.round(observed, 4).tolist()}")
            go_joint(robot, home_joints, "back")
            time.sleep(0.2)

        # ---- part 2: rotation probes via quaternion IK ----
        print("\n--- rotation probes (quaternion target, identify euler convention) ---")
        home_R = pose_to_transform(home_pose)[:3, :3]
        matches = {key: 0 for key in euler_candidates([0, 0, 0])}
        ran = 0
        for axis, delta_deg in (("x", ROT_DEG), ("y", ROT_DEG), ("z", ROT_DEG),
                                ("x", -ROT_DEG), ("z", -ROT_DEG)):
            axis_vec = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}[axis]
            delta_R = cv2.Rodrigues(np.array(axis_vec, dtype=float) * math.radians(delta_deg))[0]
            target_R = delta_R @ home_R          # rotate about BASE axis
            quat = matrix_to_quat(target_R)      # [w, x, y, z]
            q_pose = list(home_pose[:3]) + list(quat)
            code, sol = ik_joints(robot, q_pose, 0, home_joints)
            if code != 0 or joint_delta(sol, home_joints) > MAX_JOINT_STEP_DEG:
                print(f"  rot{axis}{delta_deg:+.0f}: IK refused (code={code})")
                continue
            if not go_joint(robot, sol, f"rot{axis}{delta_deg:+.0f}"):
                continue
            obs = np.array(robot.get_current_pose()[3:], dtype=float)
            obs_R_expected = target_R
            ran += 1
            for key, conv_R in euler_candidates(obs).items():
                if rot_angle_deg(conv_R, obs_R_expected) < 1.5:
                    matches[key] += 1
            print(f"  rot{axis}{delta_deg:+.0f}: readback rpy={np.round(obs, 3).tolist()}")
            go_joint(robot, home_joints, "back")
            time.sleep(0.2)

        print("\n--- euler convention score (matches/total over physical rotations) ---")
        for key, count in sorted(matches.items(), key=lambda kv: -kv[1]):
            if count > 0:
                print(f"  {key}: {count}/{ran}")
        best = max(matches.items(), key=lambda kv: kv[1])
        print(f"\nBEST MATCH: {best[0]} ({best[1]}/{ran})")
        print("err:", robot._get_current_state().get("err"))
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
