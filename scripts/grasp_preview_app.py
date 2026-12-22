"""识别 + 抓取 预览界面（OpenCV 窗口；本机没有 tkinter/PIL，所以用 cv2 画按钮）。

每次点“识别并抓取”都完整重做一次，不依赖任何固定初始位姿：
  1. 读当前法兰位姿 / 关节（操作员自己摆识别位）；
  2. 连续 3 帧识别二维码取中值，并保留识别瞬间的画面做标注；
  3. 按 2026-12-14 操作员给定的几何算抓取法兰位姿：
       罐心     = 码位置沿码自身 -X 方向 50mm
       接近方向 = 码 Z 轴（从码正面逼近）
       闭合方向 = 法兰 Y，与码 X 轴平行且水平（正着夹罐子两侧孔位）
       抓取法兰 = 罐心沿接近方向退 190mm（闭夹 25cm，尖端过罐心 6cm）
  4. 控制器 IK 预检（J2 ≤ 99°）→ 关节小步走到悬停位（法兰距罐心 350mm，
     张开 30cm 的指尖离罐 ≥ 5cm）→ 10mm 一段沿工具轴进到目标；
     每段校验位姿误差 ≤ 6mm、J2 ≤ 100°；
  5. 不动夹爪（需要夹持请手动或用夹爪指令）。

按键：鼠标点按钮；空格 = 识别并抓取；R = 只识别；Q / Esc = 退出。
"""
import json
import os
import re
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import auto_grasp as ag  # noqa: E402
from communication.qr_runtime import QRRecognitionRuntime  # noqa: E402
from utils.qr_grasp import camera_marker_in_base, load_config  # noqa: E402
from utils.rigid_transform import inverse, pose_to_transform, transform_to_pose  # noqa: E402

CONFIG_PATH = os.path.join(ROOT, "config", "qr_grasp.local.json")

# ---- 2026-12-14 操作员给定几何 ----
CAN_FROM_TAG_M = -0.05      # 罐心 = 码位置沿码自身 X 轴 -50mm
GRASP_FROM_CAN_M = 0.182    # 抓取时法兰到罐心距离。实操校准序列：
                            # 190 深12 → 202 浅20 → 180 浅8 → 172（最新）
CLOSE_CORRECTION_M = -0.010  # 沿闭合轴修正：实操反馈夹爪中心在罐心右侧 10mm，
                             # 计算罐心沿闭合轴左移 10mm（"右"= 闭合轴正方向）
JAW_OPEN_M = 0.30           # 夹爪未闭合长度 30cm（逼近时张开的指尖不能碰罐）
HOVER_BACK_M = 0.16         # 悬停法兰到罐心 190+160=350mm → 张开指尖离罐 ≥5cm
Z_BIAS_M = -0.0042          # 12-11 实测校准的高度修正
STEP_M = 0.010              # 最后一段每步 10mm
WALK_STEP_DEG = 8.0         # 关节小步每步最大 8°
MOVE_SPEED = 8
ENTRY_SPEED = 6
J2_HARD_LIMIT = 100.0        # 操作员给定：J2 超 100° 会碰撞
J2_PREVIEW_LIMIT = 99.5      # 硬限前留 0.5° 余量（几何紧时 99.2 也是合法解）

WIN = "QR grasp preview"
CANVAS_W, CANVAS_H = 1280, 720
BTN_GRASP = (30, 640, 300, 56)
BTN_RECOG = (350, 640, 260, 56)

# 码/罐固定不动 → 基座系码位姿是常量。每次可靠识别都存盘，识别退化时
# 用最近的可靠测量值兜底（两次独立识别实测只差 0.8mm，精度等价）。
TAG_CACHE_PATH = os.path.join(ROOT, "dataset", "qr_observations", "qr_tag_cache.json")
# 成功走完的关节解也存盘，作为后续 IK 的种子——控制器从当前关节迭代
# 很容易陷进扭曲分支（J1 跳 88°那种），喂给它已验证的折叠构型就能找回。
IK_SEED_CACHE = os.path.join(ROOT, "dataset", "qr_observations", "grasp_seed_cache.json")
GRASP_LOG_DIR = os.path.join(ROOT, "logs", "grasp")


def save_grasp_log(task_id, entries, header=None, result=None):
    """把一次抓取任务的过程日志和结果写入 logs/grasp/，返回文件路径。"""
    try:
        os.makedirs(GRASP_LOG_DIR, exist_ok=True)
        safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(task_id or "task")).strip("_")[:40] or "task"
        base = f"grasp_{time.strftime('%Y%m%d_%H%M%S')}_{safe}"
        path = os.path.join(GRASP_LOG_DIR, base + ".log")
        suffix = 1
        while os.path.exists(path):
            suffix += 1
            path = os.path.join(GRASP_LOG_DIR, f"{base}_{suffix}.log")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("# 自动识别抓取任务日志\n")
            handle.write(f"task_id: {task_id}\n")
            handle.write(f"started_at: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            for key, value in (header or {}).items():
                handle.write(f"{key}: {value}\n")
            if result is not None:
                handle.write("result: " + json.dumps(result, ensure_ascii=False, default=str) + "\n")
            handle.write("--- 过程日志 ---\n")
            for line in entries:
                handle.write(f"{line}\n")
        return path
    except Exception as exc:
        print("grasp log save failed:", exc)
        return None


# 2026-12-11 操作员验证过的折叠构型族（肘部回折、J1≈0，从 +X 侧够 −X 侧目标）
FOLDED_SEEDS = [[-1.0, 63.0, -120.0, -2.0, -58.0, 0.0],
                [0.0, 70.0, -130.0, 0.0, -60.0, 0.0],
                [0.0, 80.0, -110.0, 0.0, -70.0, 0.0],
                [-1.0, 63.0, -120.0, -2.0, -58.0, 90.0],
                [-1.0, 63.0, -120.0, -2.0, -58.0, -90.0]]


def load_seed_cache():
    try:
        with open(IK_SEED_CACHE, "r", encoding="utf-8") as f:
            d = json.load(f)
        return [[float(v) for v in s] for s in d.get("seeds", [])]
    except Exception:
        return []


def save_seed_cache(sol):
    try:
        seeds = [s for s in load_seed_cache() if ag.joint_delta(s, sol) > 5.0]
        seeds.insert(0, [float(v) for v in sol])
        with open(IK_SEED_CACHE, "w", encoding="utf-8") as f:
            json.dump({"seeds": seeds[:5]}, f)
    except Exception as exc:
        print("seed cache save failed:", exc)


def load_tag_cache():
    try:
        with open(TAG_CACHE_PATH, "r", encoding="utf-8") as f:
            d = json.load(f)
        return {"tag_m": np.asarray(d["tag_m"], dtype=float),
                "R": np.asarray(d["R"], dtype=float)}
    except Exception:
        return None


def save_tag_cache(tag, r_tag):
    try:
        os.makedirs(os.path.dirname(TAG_CACHE_PATH), exist_ok=True)
        with open(TAG_CACHE_PATH, "w", encoding="utf-8") as f:
            json.dump({"tag_m": [float(v) for v in tag],
                       "R": [[float(v) for v in row] for row in np.asarray(r_tag)],
                       "saved_ts": time.time()}, f)
    except Exception as exc:
        print("tag cache save failed:", exc)

STATE = {"frame": None, "last_annotated": None, "last_annotated_ts": 0.0,
         "lines": ["ready: click a button (space = recognize + grasp)"],
         "pending": None, "overlay": None, "busy": False}
CAL = {"K": None, "D": None}


def mm(p):
    return [round(float(v) * 1000.0, 1) for v in p]


def load_calibration(runtime):
    cal = runtime._camera.get_color_calibration()
    CAL["K"] = np.asarray(cal["camera_matrix"], dtype=float)
    CAL["D"] = np.asarray(cal["distortion_coefficients"], dtype=float)


def project(point_base, pose_flange, config):
    """把一个基座系 3D 点投到像素（用给定位姿下的相机外参）。"""
    t_bf = pose_to_transform(pose_flange)
    t_bc = inverse(t_bf @ np.asarray(config["T_flange_camera"], dtype=float))
    pc = (t_bc @ np.array([point_base[0], point_base[1], point_base[2], 1.0]))[:3]
    uv, _ = cv2.projectPoints(pc.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                              CAL["K"], CAL["D"])
    return int(round(float(uv[0, 0, 0]))), int(round(float(uv[0, 0, 1])))


def annotate(frame, pose_flange, config, tag, can, flange_tgt, rpy):
    """在识别瞬间的画面上画二维码坐标系、罐心、目标法兰轴。"""
    img = frame.copy()
    t_tag = pose_to_transform(list(tag) + [0.0, 0.0, 0.0])
    origin = project(tag, pose_flange, config)
    axes = [(np.array([0.04, 0, 0]), (0, 0, 255), "X"),
            (np.array([0, 0.04, 0]), (0, 255, 0), "Y"),
            (np.array([0, 0, 0.04]), (255, 0, 0), "Z")]
    for vec, color, name in axes:
        tip = project(np.asarray(tag) + vec, pose_flange, config)
        cv2.arrowedLine(img, origin, tip, color, 2, cv2.LINE_AA, tipLength=0.25)
        cv2.putText(img, name, (tip[0] + 4, tip[1] - 4), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, color, 1, cv2.LINE_AA)
    del t_tag
    cv2.circle(img, origin, 5, (0, 255, 255), -1, cv2.LINE_AA)
    can_px = project(can, pose_flange, config)
    cv2.circle(img, can_px, 8, (0, 165, 255), 2, cv2.LINE_AA)
    cv2.putText(img, "can", (can_px[0] + 10, can_px[1] + 4), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 165, 255), 1, cv2.LINE_AA)
    tgt_px = project(flange_tgt, pose_flange, config)
    cv2.drawMarker(img, tgt_px, (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
    cv2.putText(img, "flange", (tgt_px[0] + 10, tgt_px[1] - 6), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 0, 255), 1, cv2.LINE_AA)
    return img


def solve_target(tag, r_tag, cur_flange):
    """由码位姿 + 当前法兰算 (罐心, 抓取法兰位置, RPY)。

    操作员给定（2026-12-14）：
      - 罐心 = 码位置沿码自身 X 轴 -50mm；
      - 夹爪必须“正着抓”：闭合方向（法兰 Y）与码 X 轴平行且水平，
        夹罐子两侧的孔位；
      - 从码的 Z 轴方向逼近罐心（法兰 Z = ∓码 Z，指向罐心一侧）；
      - 抓取时法兰距罐心 190mm（闭夹长 25cm，尖端过罐心 6cm）。
    """
    R = np.asarray(r_tag, dtype=float)
    tagX = R[:, 0]
    tagZ = R[:, 2]
    # 码装在竖直支架上，物理上竖直；实测 pitch 在 -84.9/-86.1/-88.1 间漂移，
    # 是测量噪声（yaw/roll 一直稳定在 0 附近）。强制接近轴水平：
    # 滤掉 ±3° 姿态噪声，同时把法兰抬高 ~17mm（俯角会把法兰压向地面、推高 J2）。
    tagZ_h = np.array([tagZ[0], tagZ[1], 0.0])
    tagZ_h /= float(np.linalg.norm(tagZ_h))
    tagZ = tagZ_h
    tagZ = tagZ / float(np.linalg.norm(tagZ))
    can = np.asarray(tag, dtype=float) + CAN_FROM_TAG_M * tagX
    # 接近方向取码 Z 轴，符号选指向机械臂一侧（臂从码正面逼近）
    side = float(np.dot(tagZ, np.asarray(cur_flange, dtype=float) - can))
    tz = -tagZ if side > 0 else tagZ
    # 闭合方向 = 码 X 轴的水平投影，且与接近方向垂直（正着夹两侧）
    ty = np.array([tagX[0], tagX[1], 0.0])
    ty = ty - float(np.dot(ty, tz)) * tz
    ty /= float(np.linalg.norm(ty))
    can = can + CLOSE_CORRECTION_M * ty   # 操作员目视校准的闭合轴横向修正
    tx = np.cross(ty, tz)
    rot = np.eye(4)
    rot[:3, :3] = np.column_stack([tx, ty, tz])
    flange = can - GRASP_FROM_CAN_M * tz
    flange[2] += Z_BIAS_M
    return can, flange, [float(x) for x in transform_to_pose(rot)[3:]]


def recognize_median(runtime, config, log, need=2, rounds=2):
    """多轮 × 3 帧识别取中值，凑满 need 帧成功即提前停。

    返回 (tag, r_tag, spread_mm, snapshot_frame, nframes) 或 None（一帧都没成）。
    """
    tags, rots = [], []
    frame = None
    for r in range(rounds):
        for k in range(3):
            det, reason = ag.try_recognize(runtime, 900 + 10 * r + k)
            if det is None:
                log(f"  round {r + 1} frame {k + 1}: failed ({reason})")
                continue
            t_bm = camera_marker_in_base(config, det["robot_pose"], det["T_camera_marker"])
            tags.append(np.array(t_bm[:3, 3]))
            rots.append(np.array(t_bm[:3, :3]))
            if frame is None:
                frames = runtime._camera.get_frames()
                if frames and frames[0] is not None:
                    frame = frames[0].copy()
            if len(tags) >= need:
                break
        if len(tags) >= need:
            break
    if not tags:
        return None
    tag = np.median(np.stack(tags), axis=0)
    if len(rots) == 1:
        r_tag = rots[0]
    else:
        # 多帧姿态 SVD 平均（取离所有帧最近的旋转矩阵），比取第一帧稳
        m = np.sum(np.stack(rots), axis=0)
        u, _, vt = np.linalg.svd(m)
        r_tag = u @ vt
        if np.linalg.det(r_tag) < 0:
            r_tag = u @ np.diag([1.0, 1.0, -1.0]) @ vt
    spread = float(np.max(np.linalg.norm(np.stack(tags) - tag, axis=1))) * 1000.0
    log(f"  tag={mm(tag)}  spread={spread:.1f}mm  frames={len(tags)}")
    return tag, r_tag, spread, frame, len(tags)


def walk_joints(robot, target, log):
    """关节小步走到 target（每步 ≤8°），逐步校验 J2。"""
    start = [float(j) for j in robot.get_current_joint()]
    deltas = [t - s for s, t in zip(start, target)]
    steps = max(1, int(max(abs(d) for d in deltas) / WALK_STEP_DEG) + 1)
    for i in range(1, steps + 1):
        way = [s + d * i / steps for s, d in zip(start, deltas)]
        if way[1] > J2_HARD_LIMIT:
            log(f"  walk step {i}: J2={way[1]:.1f} over limit; aborted")
            return False
        if not robot.movej([round(v, 3) for v in way], v=MOVE_SPEED, r=0, block=1):
            log(f"  walk step {i}: movej rejected")
            return False
        actual = [float(j) for j in robot.get_current_joint()]
        err = max(abs((a - w + 180) % 360 - 180) for a, w in zip(actual, way))
        log(f"  walk {i}/{steps}: joint_err={err:.2f}deg J2={actual[1]:.1f}")
        if err > 3.0:
            log("  walk deviated; aborted")
            return False
    return True


def best_ik(robot, target, joints, log=None):
    """同一目标有多组 IK 解；按“关节移动量最小”挑一组（J2 超限的直接丢弃）。

    起始位姿可能正好落在手腕奇异点上（J5≈±90°），单次播种会给出乱跳的解，
    所以额外用几组 J4/J6 偏置的种子各解一次再比较。
    """
    seeds = [list(joints)]
    for d6 in (60.0, -60.0, 120.0, -120.0):
        s = list(joints)
        s[5] += d6
        seeds.append(s)
    for d4 in (60.0, -60.0):
        s = list(joints)
        s[3] += d4
        seeds.append(s)
    # 折叠构型模板 + 历史成功解：让控制器能跳出“当前关节附近的扭曲分支”
    for s in FOLDED_SEEDS + load_seed_cache():
        seeds.append(list(s))
    best = None
    for seed in seeds:
        sol = ag.ik_solution(robot, target, 1, seed)
        if sol is None or sol[1] > J2_PREVIEW_LIMIT:
            continue
        fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
        if float(np.linalg.norm(np.array(fk[:3]) - np.array(target[:3]))) > 0.003:
            continue
        d_j1 = abs((sol[0] - joints[0] + 180) % 360 - 180)
        d_max = max(abs((a - b + 180) % 360 - 180) for a, b in zip(sol, joints))
        d_j6 = abs((sol[5] - joints[5] + 180) % 360 - 180)
        cost = d_max + 0.5 * d_j6 + 0.5 * d_j1
        if best is None or cost < best[0]:
            best = (cost, sol)
    if log is not None and best is not None:
        log(f"  best IK: {[round(v, 1) for v in best[1]]} (cost {best[0]:.1f})")
    return None if best is None else best[1]


def line_move(robot, start_pose, end_pos, rpy, speed, label, log):
    """从 start_pose 直线走到 end_pos（姿态固定），每步校验误差和 J2。"""
    start = np.asarray(start_pose[:3], dtype=float)
    end = np.asarray(end_pos, dtype=float)
    n = max(1, int(np.ceil(float(np.linalg.norm(end - start)) / STEP_M)))
    for i in range(1, n + 1):
        way = start + (end - start) * i / n
        cmd = [float(v) for v in way] + [float(v) for v in rpy]
        if not robot.movej_p(cmd, v=speed, r=0, block=1):
            log(f"  {label} step {i}/{n}: movej_p rejected; holding")
            return False
        now = [float(v) for v in robot.get_current_pose()]
        err = float(np.linalg.norm(np.asarray(now[:3]) - way))
        j2 = float(robot.get_current_joint()[1])
        j6 = float(robot.get_current_joint()[5])
        log(f"  {label} {i}/{n}: pos_err={err * 1000:.1f}mm J2={j2:.1f} J6={j6:.1f}")
        if err > 0.006 or j2 > J2_HARD_LIMIT:
            log("  out of tolerance; stopped")
            return False
    return True


def execute(robot, flange, rpy, log):
    """悬停 → 沿工具轴进到目标法兰。返回 True 表示到位。

    悬停点优先沿接近轴后退（160/120/80/50mm 逐级尝试）；罐子离基座太近
    导致后退点落进机身时，退而求其次用“罐口上方 80mm + 后退 50mm”：
    先竖直下降到孔位高度，最后 50mm 仍是纯码 Z 轴逼近。
    """
    joints = [float(j) for j in robot.get_current_joint()]
    tz = pose_to_transform(list(flange) + list(rpy))[:3, 2]
    goal = [float(v) for v in flange] + list(rpy)
    sol_goal = best_ik(robot, goal, joints, log)
    if sol_goal is None or sol_goal[1] > J2_PREVIEW_LIMIT:
        log("  IK failed/over-limit for grasp; aborted")
        return False
    log(f"  IK grasp: {[round(v, 1) for v in sol_goal]}")

    sol_goal_n = ag.normalize_joints(sol_goal, joints)
    hover = sol_hover = mode = None
    for back in (HOVER_BACK_M, 0.12, 0.08, 0.05):
        cand = [float(v) for v in (np.asarray(flange) - back * tz)]
        sol = best_ik(robot, cand + list(rpy), joints)
        if sol is None or sol[1] > J2_PREVIEW_LIMIT:
            continue
        if ag.joint_delta(ag.normalize_joints(sol, joints), sol_goal_n) > 60.0:
            log(f"  axial hover {back * 1000:.0f}mm: IK on another branch; skipped")
            continue
        hover, sol_hover, mode = cand, sol, f"axial {back * 1000:.0f}mm"
        break
    if hover is None:
        cand = [float(v) for v in (np.asarray(flange) - 0.05 * tz + np.array([0.0, 0.0, 0.08]))]
        sol = best_ik(robot, cand + list(rpy), joints)
        if sol is None or sol[1] > J2_PREVIEW_LIMIT or \
                ag.joint_delta(ag.normalize_joints(sol, joints), sol_goal_n) > 60.0:
            log("  no reachable hover (axial and top); aborted")
            return False
        hover, sol_hover, mode = cand, sol, "top 80mm + 50mm back"
    log(f"  IK hover({mode}): {[round(v, 1) for v in sol_hover]}")

    hover_joints = ag.normalize_joints(sol_hover, joints)
    log(f"solving done; walking to hover (J2 target {hover_joints[1]:.1f})")
    if not walk_joints(robot, hover_joints, log):
        return False

    now_pose = [float(v) for v in robot.get_current_pose()]
    if mode.startswith("axial"):
        ok = line_move(robot, now_pose, flange, rpy, ENTRY_SPEED, "entry", log)
    else:
        # 兜底路径：竖直下降 80mm 到孔位高度（仍距罐 50mm），再纯轴向进 50mm
        mate_start = [float(v) for v in (np.asarray(flange) - 0.05 * tz)]
        ok = line_move(robot, now_pose, mate_start, rpy, ENTRY_SPEED, "descend", log) \
            and line_move(robot, mate_start, flange, rpy, ENTRY_SPEED, "entry", log)
    if ok:
        # 成功解入缓存，下次 IK 直接从这些关节出发
        save_seed_cache(sol_goal)
        save_seed_cache(sol_hover)
    return ok


def run_once(runtime, robot, config, do_grasp, log):
    pose = [float(v) for v in robot.get_current_pose()]
    joints = [float(j) for j in robot.get_current_joint()]
    log(f"start flange={mm(pose[:3])} joints={[round(v, 1) for v in joints]}")
    got = recognize_median(runtime, config, log)
    cache = load_tag_cache()
    if got is not None:
        tag_f, r_f, spread_f, frame, nframes = got
    else:
        tag_f = r_f = frame = None
        nframes, spread_f = 0, 0.0

    # 采纳规则（罐/码固定 → 基座系码位姿是常量）：
    #   >=2 帧成功            → 用新鲜识别（最可信），并更新缓存
    #   1 帧成功 + 缓存校验通过（位置 <8mm 且姿态 <10°）→ 用新鲜识别
    #   0/1 帧但有缓存        → 用缓存的码位姿（等价于之前某次的可靠测量）
    #   1 帧且无缓存          → 只允许识别，不允许动
    source = None
    conflict = False
    tag = r_tag = None
    if nframes >= 2:
        tag, r_tag, source = tag_f, r_f, "fresh"
    elif cache is not None and tag_f is not None and nframes == 1:
        d_pos = float(np.linalg.norm(tag_f - cache["tag_m"]))
        d_rot = ag.rotation_angle_deg(r_f, cache["R"])
        if d_pos < 0.008 and d_rot < 10.0:
            tag, r_tag, source = tag_f, r_f, "fresh xcheck"
        else:
            conflict = True
            log(f"  CONFLICT: single frame vs cache {d_pos * 1000:.1f}mm/{d_rot:.1f}deg "
                "(罐子被挪过？重新摆臂识别)")
    if source is None and not conflict and cache is not None:
        tag, r_tag, source = cache["tag_m"], cache["R"], "cache"
        log("  fresh recognition too weak; USING CACHED tag pose (罐子没被移动才有效)")
    if source is None:
        STATE["lines"] = ["recognition FAILED - motion refused (see console)"]
        return False
    if source != "cache":
        save_tag_cache(tag, r_tag)

    can_t, flange_tgt, rpy = solve_target(tag, r_tag, pose[:3])
    log(f"  source={source}  can={mm(can_t)}  target flange={mm(flange_tgt)}  "
        f"rpy={[round(v, 3) for v in rpy]}")
    if frame is not None:
        STATE["last_annotated"] = annotate(frame, pose, config, tag, can_t, flange_tgt, rpy)
        STATE["last_annotated_ts"] = time.time()
    STATE["lines"] = [
        f"tag {mm(tag)} mm  src={source}  spread {spread_f:.1f} mm ({nframes}f)",
        f"can {mm(can_t)} mm",
        f"target flange {mm(flange_tgt)} mm",
    ]
    if not do_grasp:
        log("recognize-only mode: no motion commanded")
        return True
    if source == "fresh xcheck":
        pass                     # 与缓存双确认，允许执行
    elif source == "cache":
        pass                     # 固定罐的既有测量，允许执行
    elif nframes < 2:
        log(f"  only {nframes} fresh frame; refusing to move (need >=2)")
        STATE["lines"].append("refused: <2 recognition frames")
        return False
    if spread_f > 6.0:
        log(f"  spread {spread_f:.1f}mm too large; refusing to move")
        STATE["lines"].append("refused: unstable recognition")
        return False
    ok = execute(robot, flange_tgt, rpy, log)
    final = [float(v) for v in robot.get_current_pose()]
    log(f"final flange={mm(final[:3])} J2={float(robot.get_current_joint()[1]):.1f}")
    STATE["lines"].append("grasp pose REACHED" if ok else "stopped early (see console)")
    return bool(ok)


def draw_canvas(frame, lines):
    img = cv2.resize(frame, (CANVAS_W, CANVAS_H))
    bar = img.copy()
    cv2.rectangle(bar, (0, 0), (CANVAS_W, 40 + 26 * len(lines)), (24, 24, 24), -1)
    img = cv2.addWeighted(bar, 0.55, img, 0.45, 0)
    for i, text in enumerate(lines):
        cv2.putText(img, text, (14, 32 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.62, (0, 255, 255), 1, cv2.LINE_AA)
    x, y, w, h = BTN_GRASP
    cv2.rectangle(img, (x, y), (x + w, y + h), (40, 120, 40), -1)
    cv2.rectangle(img, (x, y), (x + w, y + h), (120, 255, 120), 2)
    cv2.putText(img, "RECOGNIZE + GRASP", (x + 14, y + 36), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (255, 255, 255), 1, cv2.LINE_AA)
    x, y, w, h = BTN_RECOG
    cv2.rectangle(img, (x, y), (x + w, y + h), (60, 60, 110), -1)
    cv2.rectangle(img, (x, y), (x + w, y + h), (140, 140, 220), 2)
    cv2.putText(img, "RECOGNIZE ONLY", (x + 14, y + 36), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "space=grasp  R=recognize  1/2=rotate jaw   Q=quit",
                (CANVAS_W - 560, CANVAS_H - 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
    return img


def hit(rect, x, y):
    bx, by, bw, bh = rect
    return bx <= x <= bx + bw and by <= y <= by + bh


def on_mouse(event, x, y, flags, param):
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    if hit(BTN_GRASP, x, y):
        STATE["pending"] = "grasp"
    elif hit(BTN_RECOG, x, y):
        STATE["pending"] = "recognize"


def rotate_roll(robot, deg, log):
    """原地绕夹爪自身轴转 deg 度（位置不变），用来人工确认手指闭合方向。"""
    pose = [float(v) for v in robot.get_current_pose()]
    r_cur = pose_to_transform(pose)[:3, :3]
    a = np.radians(deg)
    rz = np.array([[np.cos(a), -np.sin(a), 0.0],
                   [np.sin(a), np.cos(a), 0.0],
                   [0.0, 0.0, 1.0]])
    rot = np.eye(4)
    rot[:3, :3] = r_cur @ rz
    rpy = [float(v) for v in transform_to_pose(rot)[3:]]
    tgt = [float(v) for v in pose[:3]] + rpy
    joints = [float(j) for j in robot.get_current_joint()]
    sol = best_ik(robot, tgt, joints, log)
    if sol is None:
        log("  roll rotate: IK failed (try a pose away from J5=+-90)")
        return
    sol = ag.normalize_joints(sol, joints)
    log(f"  roll {deg:+.0f}deg -> joints {[round(v, 1) for v in sol]}")
    if walk_joints(robot, sol, log):
        r = pose_to_transform(tgt)[:3, :3]
        log(f"  now tool X={np.round(r[:, 0], 3).tolist()} "
            f"Y={np.round(r[:, 1], 3).tolist()} Z={np.round(r[:, 2], 3).tolist()}")


def main():
    config = load_config(CONFIG_PATH)
    ag.apply_tuning(config)
    # 识别任务的超时是整个任务（含 3 帧）共享的，给足余量
    ag.RECOGNIZE_TIMEOUT_MS = max(int(ag.RECOGNIZE_TIMEOUT_MS), 30000)
    runtime = QRRecognitionRuntime(config_path=CONFIG_PATH, qr_config=config)
    init = runtime.control("initialize", {})
    if not init.get("accepted"):
        print("initialize failed:", init)
        return 1
    robot = runtime._robot
    load_calibration(runtime)
    print("标准几何: 罐心=码-50mm(码X), 接近=码Z轴, 法兰=罐心-190mm(码Z), 闭合=码X水平")
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WIN, on_mouse)
    try:
        while True:
            if STATE["pending"] in ("grasp", "recognize"):
                do_grasp = STATE["pending"] == "grasp"
                STATE["pending"] = None
                STATE["busy"] = True   # 识别期间停止抢相机帧，否则每帧会被拖到超时
                STATE["lines"] = ["running... (watch the console)"]
                cv2.imshow(WIN, draw_canvas(STATE["frame"] if STATE["frame"] is not None
                                            else np.zeros((CANVAS_H, CANVAS_W, 3), np.uint8),
                                            STATE["lines"]))
                cv2.waitKey(1)
                preview_log = []

                def preview_log_print(message):
                    text = str(message)
                    print(text)
                    preview_log.append(f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {text}")

                preview_task_id = f"preview-{time.strftime('%Y%m%d_%H%M%S')}"
                try:
                    ok = bool(run_once(runtime, robot, config, do_grasp, preview_log_print))
                    if do_grasp:
                        save_grasp_log(
                            preview_task_id, preview_log,
                            header={"source": "grasp_preview_app", "config": CONFIG_PATH},
                            result={"success": ok},
                        )
                except Exception as exc:  # 单次失败不影响界面
                    print("run failed:", exc)
                    preview_log.append(f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] run failed: {exc}")
                    STATE["lines"] = [f"run failed: {exc}"]
                    if do_grasp:
                        save_grasp_log(
                            preview_task_id, preview_log,
                            header={"source": "grasp_preview_app", "config": CONFIG_PATH},
                            result={"success": False, "error": str(exc)},
                        )
                finally:
                    STATE["busy"] = False

            frames = None if STATE["busy"] else runtime._camera.get_frames()
            if frames and frames[0] is not None:
                STATE["frame"] = frames[0]
            base = STATE["frame"]
            if base is None:
                base = np.zeros((CANVAS_H, CANVAS_W, 3), np.uint8)
            use_annotated = (STATE["last_annotated"] is not None
                             and time.time() - STATE["last_annotated_ts"] < 4.0)
            shown = STATE["last_annotated"] if use_annotated else base
            cv2.imshow(WIN, draw_canvas(shown, STATE["lines"]))
            key = cv2.waitKey(30) & 0xFF
            if key in (27, ord('q')):
                break
            if key == 32:
                STATE["pending"] = "grasp"
            elif key in (ord('r'), ord('R')):
                STATE["pending"] = "recognize"
            elif key == ord('1'):
                rotate_roll(robot, 90.0, print)
            elif key == ord('2'):
                rotate_roll(robot, -90.0, print)
    finally:
        cv2.destroyAllWindows()
        try:
            runtime.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
