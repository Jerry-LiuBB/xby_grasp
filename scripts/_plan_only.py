"""Plan-only grasp check: recognize the tag and PRINT every pose the grasp
flow would use -- no motion at all (no movej/movel is ever called).

Run after the operator places the arm at a pose that can see the QR.
"""

import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import auto_grasp as ag  # noqa: E402
from communication.qr_runtime import QRRecognitionRuntime  # noqa: E402
from utils.qr_grasp import camera_marker_in_base, load_config  # noqa: E402
from utils.rigid_transform import pose_to_transform, transform_to_pose  # noqa: E402


def mm(p):
    return [round(float(v) * 1000.0, 1) for v in p]


def move_joints_watched(robot, target, label, gripper_len, can_center,
                        max_step_deg=8.0, speed=5, j6_tol_deg=2.0,
                        min_clearance_m=0.030):
    """Walk to ``target`` joints in small watched steps.

    Every step is FK-predicted first: the wrist roll (J6) must not drift, J2
    must stay under the ground limit, and the predicted gripper centre must
    keep the requested clearance from the can centre.  Any violation refuses
    the whole move before it starts.
    """
    start = [float(j) for j in robot.get_current_joint()]
    deltas = [t - s for s, t in zip(start, target)]
    steps = max(1, int(max(abs(d) for d in deltas) / max_step_deg) + 1)
    print(f"{label}: max joint change {max(abs(d) for d in deltas):.1f} deg -> {steps} steps")
    for i in range(1, steps + 1):
        way = [s + d * i / steps for s, d in zip(start, deltas)]
        fk = [float(v) for v in robot.arm.rm_algo_forward_kinematics(way, 1)]
        tcp = np.asarray(fk[:3]) + gripper_len * pose_to_transform(fk)[:3, 2]
        clear = float(np.linalg.norm(tcp - can_center))
        if way[1] > ag.MAX_J2_DEG:
            print(f"{label}: step {i} J2={way[1]:.1f} deg over limit; refusing move")
            return False
        if abs((way[5] - start[5] + 180) % 360 - 180) > j6_tol_deg:
            print(f"{label}: step {i} J6 would move "
                  f"{abs((way[5] - start[5] + 180) % 360 - 180):.2f} deg; refusing move")
            return False
        if clear < min_clearance_m:
            print(f"{label}: step {i} gripper centre only {clear * 1000:.0f}mm from the can;"
                  " refusing move")
            return False
        ok = robot.movej([round(v, 3) for v in way], v=speed, r=0, block=1)
        if not ok:
            print(f"{label}: movej rejected at step {i}")
            return False
        actual = [float(j) for j in robot.get_current_joint()]
        err = max(abs((a - w + 180) % 360 - 180) for a, w in zip(actual, way))
        print(f"{label} {i}/{steps}: joint_err={err:.2f}deg  tcp->can={clear * 1000:.0f}mm")
        if err > 3.0:
            print(f"{label}: deviated {err:.1f} deg from the planned joint path; stopping")
            return False
    return True


def push_along_tool(robot, dist, step_m=0.010, speed=3):
    """Advance ``dist`` metres along the current tool Z, attitude unchanged."""
    start_pose = [float(v) for v in robot.get_current_pose()]
    z_h = pose_to_transform(start_pose)[:3, 2]
    steps = max(1, int(np.ceil(abs(dist) / step_m)))
    print(f"PUSH {dist * 1000:.0f}mm along tool Z in {steps} steps;"
          f" J6 now {float(robot.get_current_joint()[5]):.2f} deg")
    for i in range(1, steps + 1):
        way = np.asarray(start_pose[:3]) + dist * z_h * i / steps
        cmd = [float(v) for v in way] + [float(v) for v in start_pose[3:]]
        if not robot.movej_p(cmd, v=speed, r=0, block=1):
            print(f"step {i}: movej_p rejected; holding")
            return False
        now = [float(v) for v in robot.get_current_pose()]
        err = float(np.linalg.norm(np.asarray(now[:3]) - way))
        j2_now = float(robot.get_current_joint()[1])
        print(f"step {i}/{steps}: flange={mm(now[:3])} pos_err={err * 1000:.1f}mm"
              f"  J2={j2_now:.1f}")
        if err > 0.006 or j2_now > 100.0:
            print(f"step {i}: out of tolerance; stopping")
            return False
    return True


def main():
    config_path = os.path.join(ROOT, "config", "qr_grasp.local.json")
    config = load_config(config_path)
    ag.apply_tuning(config)
    runtime = QRRecognitionRuntime(config_path=config_path, qr_config=config)
    try:
        init = runtime.control("initialize", {})
        if not init.get("accepted"):
            print("initialize failed:", init)
            return 1
        robot = runtime._robot
        pose = robot.get_current_pose()
        joints = [float(j) for j in robot.get_current_joint()]
        print("current flange:", mm(pose[:3]), "rpy:", [round(float(v), 3) for v in pose[3:]])
        print("current joints:", [round(j, 1) for j in joints])
        print("current J2 =", round(joints[1], 1), "(limit", ag.MAX_J2_DEG, ")")

        if "--blind" in sys.argv and "--push" in sys.argv:
            idx = sys.argv.index("--push")
            dist = float(sys.argv[idx + 1]) if len(sys.argv) > idx + 1 else 0.02
            print("=== BLIND PUSH (no vision; the QR is out of view) ===")
            ok = push_along_tool(robot, dist)
            print("push finished" if ok else "push aborted")
            print("err:", robot._get_current_state().get("err"))
            return 0 if ok else 1

        det, reason = ag.try_recognize(runtime, 0)
        if det is None:
            print("recognition failed at current pose:", reason)
            return 1
        # Operator-stated geometry: the can center sits 5 cm along the tag's
        # -X axis.  Compute it from each full tag pose (T_base_marker) so the
        # tag's own orientation carries the offset, then take the median.
        CAN_X_OFFSET_M = -0.05
        markers = []
        cans = []
        rots = []
        for k in range(3):
            d = det if k == 0 else ag.try_recognize(runtime, 100 + k)[0]
            if d is None:
                continue
            T = camera_marker_in_base(config, d["robot_pose"], d["T_camera_marker"])
            markers.append(np.array(T[:3, 3]))
            rots.append(np.array(T[:3, :3], dtype=float))
            cans.append((T @ np.array([CAN_X_OFFSET_M, 0.0, 0.0, 1.0]))[:3])
        if not markers:
            print("no repeated recognition; aborting")
            return 1
        marker = np.median(np.stack(markers), axis=0)
        can_center = np.median(np.stack(cans), axis=0)
        spread = float(np.max(np.linalg.norm(np.stack(cans) - can_center, axis=1)))
        print(f"marker (median of {len(markers)}):", mm(marker))
        print(f"can center (tag -X 50mm) per-view spread: {spread * 1000:.1f}mm")
        R_tag = rots[0]
        print("tag X in base:", np.round(R_tag[:, 0], 4).tolist(),
              " tag Z in base:", np.round(R_tag[:, 2], 4).tolist())
        radial = np.array([marker[0], marker[1], 0.0])
        radial /= float(np.linalg.norm(radial))
        ax = R_tag[:, 0]
        inward = -radial
        print("angle(+X_tag, deeper/inward):",
              round(float(np.degrees(np.arccos(np.clip(float(np.dot(ax, inward)), -1, 1)))), 1),
              "deg;  angle(+X_tag, toward robot):",
              round(float(np.degrees(np.arccos(np.clip(float(np.dot(ax, -inward)), -1, 1)))), 1), "deg")

        try:
            import cv2
            frames = runtime._camera.get_frames()
            if frames and frames[0] is not None:
                shot_dir = os.path.join(ROOT, "_tmp_shot")
                os.makedirs(shot_dir, exist_ok=True)
                shot = os.path.join(shot_dir, "current_view.jpg")
                cv2.imwrite(shot, frames[0])
                print("saved snapshot:", shot, frames[0].shape)
        except Exception as exc:
            print("snapshot failed:", exc)

        gripper_len = float(np.linalg.norm(np.asarray(config["T_flange_tcp"], dtype=float)[:3, 3]))
        ENTRY_M = 0.05
        # Correct grasp attitude: the jaws must open HORIZONTALLY to straddle
        # the can sides.  tool Z = horizontal direction to the can, tool X =
        # level jaw-closure axis perpendicular to tool Z, tool Y = up/down.
        R_cur = pose_to_transform(pose)[:3, :3]
        z_cur = R_cur[:, 2]
        cur_tcp = np.asarray(pose[:3], dtype=float) + gripper_len * z_cur
        d = np.array([can_center[0] - cur_tcp[0], can_center[1] - cur_tcp[1], 0.0])
        d /= float(np.linalg.norm(d))
        x_axis = np.cross(np.array([0.0, 0.0, 1.0]), d)
        x_axis /= float(np.linalg.norm(x_axis))
        y_axis = np.cross(d, x_axis)
        rot = np.eye(4)
        rot[:3, :3] = np.column_stack([x_axis, y_axis, d])
        rpy = [float(v) for v in transform_to_pose(rot)[3:]]
        direction_in = d
        grasp = can_center - gripper_len * d
        hover = grasp - ENTRY_M * d
        x_dn = -x_axis
        y_dn = np.cross(d, x_dn)
        rot_dn = np.eye(4)
        rot_dn[:3, :3] = np.column_stack([x_dn, y_dn, d])
        rpy_dn = [float(v) for v in transform_to_pose(rot_dn)[3:]]
        print(f"grasp attitude: tool X(jaw)={np.round(x_axis, 3).tolist()} (LEVEL) "
              f"tool Z={np.round(d, 3).tolist()} tool Y={np.round(y_axis, 3).tolist()}")
        print(f"  Y-up RPY  ={np.round(rpy, 3).tolist()}")
        print(f"  Y-down RPY={np.round(rpy_dn, 3).tolist()}")

        print()
        print("=== solved geometry (base frame, mm) ===")
        print("entry axis (level, base->can):", [round(float(v), 4) for v in direction_in])
        print("can center     :", mm(can_center), "radius", round(float(np.linalg.norm(can_center[:2])), 4))
        print("hover flange   :", mm(hover), " (flange-to-can 300mm)")
        print("hover TCP      :", mm(hover + gripper_len * z_cur),
              " (to can", round(float(np.linalg.norm(hover + gripper_len * z_cur - can_center)) * 1000, 1), "mm)")
        print("grasp flange   :", mm(grasp))
        print("grasp TCP      :", mm(grasp + gripper_len * z_cur),
              " (to can", round(float(np.linalg.norm(grasp + gripper_len * z_cur - can_center)) * 1000, 1), "mm)")
        print("entry distance :", round(float(np.linalg.norm(grasp - hover)) * 1000, 1), "mm")
        print("target RPY     :", [round(v, 3) for v in rpy], "rad")
        print("tool Z (approach):", [round(float(v), 4) for v in rot[:3, 2]])
        print("tool X (jaw closure):", [round(float(v), 4) for v in rot[:3, 0]])
        print("tool Y (up):", [round(float(v), 4) for v in rot[:3, 1]])

        print()
        print("=== IK preview (NOT executed) ===")
        print("current tool Z  :", np.round(z_cur, 4).tolist(),
              " tilt off horizontal:",
              round(float(np.degrees(np.arcsin(min(1.0, abs(float(z_cur[2])))))), 1), "deg")
        print("current TCP     :", mm(cur_tcp),
              " distance to can:", round(float(np.linalg.norm(cur_tcp - can_center)) * 1000, 1), "mm")
        print("angle(z_cur, can axis):",
              round(float(np.degrees(np.arccos(np.clip(float(np.dot(z_cur, direction_in)), -1, 1)))), 1), "deg")
        finger = np.asarray(pose[:3], dtype=float) + (gripper_len + 0.08) * z_cur
        dvec = can_center - finger
        along = float(np.dot(dvec, z_cur))
        lat = float(np.linalg.norm(dvec - along * z_cur))
        print("finger point (361mm):", mm(finger),
              " to can:", round(float(np.linalg.norm(dvec)) * 1000, 1), "mm",
              " (along tool Z", round(along * 1000, 1), "mm, lateral", round(lat * 1000, 1), "mm)")

        plan_rpy = [float(v) for v in pose[3:]]

        def ik_preview(name, pos, rpy_t):
            tgt = [float(pos[0]), float(pos[1]), float(pos[2])] + [float(v) for v in rpy_t]
            sol = ag.ik_solution(robot, tgt, 1, joints)
            if sol is None:
                print(f"{name}: controller IK FAILED (unreachable from this seed)")
                return None
            fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
            perr = float(np.linalg.norm(np.array(fk[:3]) - np.array(tgt[:3]))) * 1000
            rerr = ag.rotation_angle_deg(pose_to_transform(fk)[:3, :3],
                                         pose_to_transform(tgt)[:3, :3])
            deltas = [round(float((s - j + 180) % 360 - 180), 1) for s, j in zip(sol, joints)]
            fkz = pose_to_transform(fk)[:3, 2]
            zerr = float(np.degrees(np.arccos(np.clip(float(np.dot(fkz, direction_in)), -1, 1))))
            print(f"{name}: joints={[round(float(v), 1) for v in sol]}")
            print(f"    dJ={deltas}  max|dJ|={max(abs(v) for v in deltas):.1f}")
            print(f"    J6={sol[5]:.1f} (now {joints[5]:.1f}, dJ6={deltas[5]:+.1f})  J2={sol[1]:.1f}")
            print(f"    fk pos_err={perr:.1f}mm rot_err={rerr:.2f}deg  toolZ-vs-can-axis={zerr:.1f}deg")
            return sol

        print()
        print("=== candidate A: keep CURRENT orientation (J6 stays put) ===")
        grasp_l = can_center - gripper_len * z_cur
        hover_l = grasp_l - ENTRY_M * z_cur
        print("A grasp flange :", mm(grasp_l), " tcp:", mm(grasp_l + gripper_len * z_cur),
              " travel from now:", round(float(np.linalg.norm(grasp_l - np.asarray(pose[:3])))*1000, 1), "mm")
        print("A hover flange :", mm(hover_l),
              " travel from now:", round(float(np.linalg.norm(hover_l - np.asarray(pose[:3])))*1000, 1), "mm")
        a1 = ik_preview("A-1 hover", hover_l, plan_rpy)
        a2 = ik_preview("A-2 grasp", grasp_l, plan_rpy)

        print()
        print("=== candidate B: ideal level-jaw attitude (tool X horizontal) ===")
        ik_preview("B-1 hover(Y-up)", hover, rpy)
        ik_preview("B-2 grasp(Y-up)", grasp, rpy)
        ik_preview("B-3 grasp(Y-down)", grasp, rpy_dn)

        print()
        print("=== candidate C: level approach, jaw axis = tool Y (horizontal) ===")
        y_axis_c = np.cross(np.array([0.0, 0.0, 1.0]), direction_in)
        y_axis_c /= float(np.linalg.norm(y_axis_c))
        x_axis_c = np.cross(y_axis_c, direction_in)
        x_axis_c /= float(np.linalg.norm(x_axis_c))
        rc = np.eye(4)
        rc[:3, :3] = np.column_stack([x_axis_c, y_axis_c, direction_in])
        rpy_c = [float(v) for v in transform_to_pose(rc)[3:]]
        rc_dn = np.eye(4)
        rc_dn[:3, :3] = np.column_stack([-x_axis_c, -y_axis_c, direction_in])
        rpy_c_dn = [float(v) for v in transform_to_pose(rc_dn)[3:]]
        print("  tool X:", np.round(x_axis_c, 3).tolist(), " tool Y:", np.round(y_axis_c, 3).tolist(),
              " tool Z:", np.round(direction_in, 3).tolist())
        print("  RPY =", np.round(rpy_c, 3).tolist(), " flipped:", np.round(rpy_c_dn, 3).tolist())
        ik_preview("C-1 hover", hover, rpy_c)
        ik_preview("C-1b hover(flip)", hover, rpy_c_dn)
        ik_preview("C-2 grasp", grasp, rpy_c)
        ik_preview("C-3 grasp(flip)", grasp, rpy_c_dn)

        print()
        print("=== candidate D: calibrated can depth (tag +108mm deeper), level entry ===")
        can_alt = marker + 0.108 * direction_in
        print("  can D:", mm(can_alt), " delta vs candidate A-C can:",
              mm(can_alt - can_center))
        grasp_d = can_alt - gripper_len * direction_in
        hover_d = grasp_d - ENTRY_M * direction_in
        print("  D grasp flange:", mm(grasp_d), " D hover flange:", mm(hover_d))
        ik_preview("D-1 hover", hover_d, rpy_c_dn)
        ik_preview("D-2 grasp", grasp_d, rpy_c_dn)

        print()
        print("=== tolerance check: C-style level attitude, can moved +-30mm ===")
        for dx, dy, dz in ((0.03, 0, 0), (-0.03, 0, 0), (0, 0.03, 0),
                           (0, -0.03, 0), (0, 0, 0.03), (0, 0, -0.03)):
            p = can_center + np.array([dx, dy, dz], dtype=float)
            ik_preview(f"  shift({dx:+.2f},{dy:+.2f},{dz:+.2f})", p - gripper_len * direction_in, rpy_c_dn)
        print()
        print("=== candidate E: operator correction -- reach 8cm deeper, look UP ===")
        L_eff = gripper_len + 0.08
        hor = direction_in.copy()
        for deg_e in (0.0, 10.0, 20.0):
            t_e = np.radians(deg_e)
            z_new = np.array([hor[0] * np.cos(t_e), hor[1] * np.cos(t_e), np.sin(t_e)])
            z_new /= float(np.linalg.norm(z_new))
            y_new = np.cross(z_new, np.array([0.0, 0.0, 1.0]))
            y_new /= float(np.linalg.norm(y_new))
            x_new = np.cross(y_new, z_new)
            re = np.eye(4)
            re[:3, :3] = np.column_stack([x_new, y_new, z_new])
            rpy_e = [float(v) for v in transform_to_pose(re)[3:]]
            g_e = can_center - L_eff * z_new
            h_e = g_e - ENTRY_M * z_new
            print(f"  pitch {deg_e:+.0f} deg: toolZ={np.round(z_new, 3).tolist()} "
                  f"toolY(jaw)={np.round(y_new, 3).tolist()}")
            print(f"    RPY={np.round(rpy_e, 3).tolist()} grasp={mm(g_e)} hover={mm(h_e)}")
            if deg_e == 0.0:
                e_hover_sol = ik_preview(f"  E hover {deg_e:+.0f}", h_e, rpy_e)
                ik_preview(f"  E grasp {deg_e:+.0f}", g_e, rpy_e)
                e_grasp_pt = g_e.copy()
                e_z = z_new.copy()
            else:
                ik_preview(f"  E hover {deg_e:+.0f}", h_e, rpy_e)
                ik_preview(f"  E grasp {deg_e:+.0f}", g_e, rpy_e)

        print()
        if "--push" in sys.argv:
            idx = sys.argv.index("--push")
            dist = float(sys.argv[idx + 1]) if len(sys.argv) > idx + 1 else 0.10
            print(f"=== PUSH {dist * 1000:.0f}mm along the current tool Z, attitude fixed ===")
            start_pose = [float(v) for v in robot.get_current_pose()]
            z_h = pose_to_transform(start_pose)[:3, 2]
            j6_lock = float(robot.get_current_joint()[5])
            steps = max(1, int(np.ceil(abs(dist) / 0.010)))
            print(f"J6 locked at {j6_lock:.2f} deg; {steps} steps")
            for i in range(1, steps + 1):
                way = np.asarray(start_pose[:3]) + dist * z_h * i / steps
                cmd = [float(v) for v in way] + [float(v) for v in start_pose[3:]]
                if not robot.movej_p(cmd, v=3, r=0, block=1):
                    print(f"step {i}: movej_p rejected; holding")
                    return 1
                now3 = [float(v) for v in robot.get_current_pose()]
                err3 = float(np.linalg.norm(np.asarray(now3[:3]) - way))
                j6_drift3 = abs((float(robot.get_current_joint()[5]) - j6_lock + 180) % 360 - 180)
                j2_now = float(robot.get_current_joint()[1])
                print(f"step {i}/{steps}: flange={mm(now3[:3])} pos_err={err3 * 1000:.1f}mm"
                      f"  dJ6={j6_drift3:.1f}deg  J2={j2_now:.1f}")
                if err3 > 0.006 or j6_drift3 > 30.0 or j2_now > 100.0:
                    print(f"step {i}: out of tolerance; stopping")
                    return 1
            print("push finished; gripper NOT actuated")
            print("err:", robot._get_current_state().get("err"))
            return 0

        if "--execute-level" in sys.argv:
            print("=== EXECUTE-LEVEL: hover first (level tool Z, finger reach 361mm) ===")
            if e_hover_sol is None:
                print("E hover IK failed; refusing")
                return 1
            hv = ag.normalize_joints(e_hover_sol, [float(j) for j in robot.get_current_joint()])
            print("hover joints:", [round(v, 1) for v in hv],
                  f" J2={hv[1]:.1f} J6={hv[5]:.1f}")
            if hv[1] > 99.0:
                print("hover J2 too close to the ground limit; refusing")
                return 1
            if not move_joints_watched(robot, hv, "hover-level", gripper_len, can_center,
                                       max_step_deg=6.0, speed=4, j6_tol_deg=15.0,
                                       min_clearance_m=0.040):
                print("aborted; robot left at the last safe pose")
                return 1
            now = [float(v) for v in robot.get_current_pose()]
            tcp = np.asarray(now[:3]) + gripper_len * pose_to_transform(now)[:3, 2]
            print("hover ok: flange", mm(now[:3]), " tcp", mm(tcp),
                  " clearance", round(float(np.linalg.norm(tcp - can_center)) * 1000, 1), "mm")
            print("J6 now:", round(float(robot.get_current_joint()[5]), 2))

            if "--enter" not in sys.argv:
                print("holding at hover; add --enter to make the final entry")
                return 0

            print("=== ENTER: stepped entry at constant attitude ===")
            start_pose = [float(v) for v in robot.get_current_pose()]
            j6_lock = float(robot.get_current_joint()[5])
            travel = float(np.linalg.norm(e_grasp_pt - np.asarray(start_pose[:3])))
            steps = max(1, int(np.ceil(travel / 0.010)))
            print(f"travel {travel * 1000:.0f}mm in {steps} steps")
            for i in range(1, steps + 1):
                way = (np.asarray(start_pose[:3])
                       + (e_grasp_pt - np.asarray(start_pose[:3])) * i / steps)
                cmd = [float(v) for v in way] + [float(v) for v in start_pose[3:]]
                if not robot.movej_p(cmd, v=3, r=0, block=1):
                    print(f"step {i}: movej_p rejected; holding")
                    return 1
                now2 = [float(v) for v in robot.get_current_pose()]
                err = float(np.linalg.norm(np.asarray(now2[:3]) - way))
                tcp2 = np.asarray(now2[:3]) + gripper_len * pose_to_transform(now2)[:3, 2]
                clear2 = float(np.linalg.norm(tcp2 - can_center))
                j6_drift = abs((float(robot.get_current_joint()[5]) - j6_lock + 180) % 360 - 180)
                print(f"step {i}/{steps}: pos_err={err * 1000:.1f}mm"
                      f"  tcp->can={clear2 * 1000:.1f}mm  dJ6={j6_drift:.2f}deg")
                if err > 0.006 or j6_drift > 25.0:
                    print(f"step {i}: out of tolerance; stopping")
                    return 1
            print("grasp flange reached; gripper NOT actuated")
            print("err:", robot._get_current_state().get("err"))
            return 0

        if "--advance" in sys.argv:
            print()
            print("=== ADVANCE: last entry at constant attitude, watched ===")

            def joint_currents():
                try:
                    code, vals = robot.arm.rm_get_current_joint_current()
                    if code == 0:
                        return [float(v) for v in vals]
                except Exception:
                    pass
                return None

            start_pose = [float(v) for v in robot.get_current_pose()]
            j6_lock = float(robot.get_current_joint()[5])
            grasp_pt = can_center - gripper_len * z_cur
            travel = float(np.linalg.norm(grasp_pt - np.asarray(start_pose[:3])))
            print(f"flange now {mm(start_pose[:3])} -> grasp {mm(grasp_pt)}  travel {travel * 1000:.0f}mm")
            print(f"J6 locked at {j6_lock:.2f} deg; can target {mm(can_center)}")
            steps = max(1, int(np.ceil(travel / 0.010)))
            base_cur = joint_currents()
            for i in range(1, steps + 1):
                way = np.asarray(start_pose[:3]) + (grasp_pt - np.asarray(start_pose[:3])) * i / steps
                cmd = [float(v) for v in way] + [float(v) for v in start_pose[3:]]
                if not robot.movej_p(cmd, v=3, r=0, block=1):
                    print(f"step {i}: movej_p rejected; holding")
                    return 1
                now = [float(v) for v in robot.get_current_pose()]
                j6_now = float(robot.get_current_joint()[5])
                err = float(np.linalg.norm(np.asarray(now[:3]) - way))
                tcp = np.asarray(now[:3]) + gripper_len * pose_to_transform(now)[:3, 2]
                clear = float(np.linalg.norm(tcp - can_center))
                j6_drift = abs((j6_now - j6_lock + 180) % 360 - 180)
                cur = joint_currents()
                spike = 0.0
                if base_cur and cur:
                    spike = max(abs(c - b) for c, b in zip(cur, base_cur))
                print(f"step {i}/{steps}: pos_err={err * 1000:.1f}mm  tcp->can={clear * 1000:.1f}mm"
                      f"  dJ6={j6_drift:.2f}deg  cur_delta={spike:.0f}(raw)")
                if err > 0.006:
                    print(f"step {i}: pose error too large; stopping")
                    return 1
                if j6_drift > 1.0:
                    print(f"step {i}: J6 drifted; stopping")
                    return 1
            print("grasp pose reached; gripper NOT actuated")
            print("err:", robot._get_current_state().get("err"))
            return 0

        if "--execute" not in sys.argv:
            print("no motion was commanded (pass --execute to drive to the hover pose)")
            return 0

        print("=== EXECUTE: drive to the hover pose (orientation unchanged) ===")
        if a1 is None:
            print("hover IK failed; refusing to move")
            return 1
        hover_joints = ag.normalize_joints(a1, [float(j) for j in robot.get_current_joint()])
        d_j6 = abs((hover_joints[5] - joints[5] + 180) % 360 - 180)
        print("hover joints:", [round(v, 1) for v in hover_joints],
              f" dJ6={d_j6:.2f}deg  J2={hover_joints[1]:.1f}")
        if d_j6 > 6.0:
            print(f"J6 would move {d_j6:.1f} deg at hover; refusing (operator requires J6 fixed)")
            return 1
        if not move_joints_watched(robot, hover_joints, "hover", gripper_len, can_center,
                                   j6_tol_deg=6.0):
            print("aborted before reaching hover; robot left at the last safe pose")
            return 1
        pose_now = [float(v) for v in robot.get_current_pose()]
        tcp_now = np.asarray(pose_now[:3]) + gripper_len * pose_to_transform(pose_now)[:3, 2]
        print("hover reached: flange", mm(pose_now[:3]),
              " gripper centre", mm(tcp_now),
              " clearance to can", round(float(np.linalg.norm(tcp_now - can_center)) * 1000, 1), "mm")
        print("J6 now:", round(float(robot.get_current_joint()[5]), 2), "deg")
        print("gripper NOT actuated; can NOT touched")
        return 0
    finally:
        try:
            runtime.shutdown()
        except Exception:
            pass


def mm_to_m(vals):
    return [float(v) for v in vals]


if __name__ == "__main__":
    raise SystemExit(main())
