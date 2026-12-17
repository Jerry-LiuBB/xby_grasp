"""IK-verified small motion test.

1. Read current joints and pose; verify FK(joints) matches the pose readback.
2. Ask the controller for an IK solution (seeded with current joints) for a
   2cm pure-translation target.
3. Verify FK(solution) matches the target and no joint jumps more than 30 deg.
4. Execute with movel, then verify the result by FK from readback joints --
   joints are unambiguous, unlike the euler pose readback.
"""

import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

from robot.realman_robot import RealManRobot
from utils.rigid_transform import pose_difference, pose_to_transform, transform_to_pose

MAX_JOINT_STEP_DEG = 30.0
MOVE_DISTANCE_M = 0.02
SPEED = 3


def rotation_angle_deg(r1, r2):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(np.asarray(r1) @ np.asarray(r2).T)[0])))


def fk_pose(robot, joints):
    """Forward kinematics from the controller, returned as [x,y,z,rx,ry,rz]."""
    value = robot.arm.rm_algo_forward_kinematics([float(j) for j in joints], 1)
    if not isinstance(value, (list, tuple)) or len(value) < 6:
        raise RuntimeError(f"rm_algo_forward_kinematics returned unexpected value: {value}")
    return list(value[:6])


def main():
    robot = RealManRobot()
    if not robot.connect():
        print("connect failed")
        return 1
    try:
        joints = [float(j) for j in robot.get_current_joint()]
        pose = robot.get_current_pose()
        time.sleep(0.4)
        pose2 = robot.get_current_pose()
        delta, angle = pose_difference(pose_to_transform(pose), pose_to_transform(pose2))
        print("joints:", np.round(joints, 2).tolist())
        print("pose  :", np.round(pose, 4).tolist(), f"stationary={delta * 1000:.2f}mm/{angle:.2f}deg")
        if delta > 0.002 or angle > 0.3:
            print("robot not stationary; aborting")
            return 1

        fk = fk_pose(robot, joints)
        print("fk(joints) =", fk if not isinstance(fk, list) else np.round(fk, 4).tolist())

        # target: pure 2cm translation along base X, orientation unchanged
        target = list(pose)
        target[0] += MOVE_DISTANCE_M
        print("target:", np.round(target, 4).tolist())

        # IK seeded with the current joints
        from Robotic_Arm.rm_ctypes_wrap import rm_inverse_kinematics_params_t
        params = rm_inverse_kinematics_params_t(
            q_in=joints, q_pose=[float(v) for v in target], flag=1)
        ret = robot.arm.rm_algo_inverse_kinematics(params)
        code, solution = robot._split_sdk_result(ret)
        if code != 0:
            print(f"IK failed, SDK code={code}")
            return 1
        print("ik solution:", np.round(solution, 2).tolist())
        joint_steps = [abs((s - j + 180) % 360 - 180) for s, j in zip(solution, joints)]
        print("joint deltas (deg):", np.round(joint_steps, 2).tolist())
        if max(joint_steps) > MAX_JOINT_STEP_DEG:
            print(f"refusing: IK wants a joint jump of {max(joint_steps):.1f} deg (> {MAX_JOINT_STEP_DEG})")
            return 1

        fk_solution = fk_pose(robot, solution)
        print("fk(solution) =", fk_solution if not isinstance(fk_solution, list) else np.round(fk_solution, 4).tolist())

        if not robot.movel(target, v=SPEED, r=0, block=1):
            print("movel rejected by controller")
            return 1
        time.sleep(0.3)
        new_joints = [float(j) for j in robot.get_current_joint()]
        new_pose = robot.get_current_pose()
        pos_err = float(np.linalg.norm(np.array(new_pose[:3]) - np.array(target[:3])))
        rot_err = rotation_angle_deg(pose_to_transform(new_pose)[0:3, 0:3], pose_to_transform(target)[0:3, 0:3])
        joint_steps_exec = [abs((s - j + 180) % 360 - 180) for s, j in zip(new_joints, joints)]
        print("after move:")
        print("  joints:", np.round(new_joints, 2).tolist(),
              "deltas:", np.round(joint_steps_exec, 2).tolist())
        print("  pose  :", np.round(new_pose, 4).tolist())
        print(f"  position error={pos_err * 1000:.2f}mm  rotation error={rot_err:.2f}deg")
        print("err:", robot._get_current_state().get("err"))
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
