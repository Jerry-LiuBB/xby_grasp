"""离线探测：对缓存目标逐一打印悬停候选在各种子下的 IK 结果（不动臂）。"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

import auto_grasp as ag  # noqa: E402
import grasp_preview_app as app  # noqa: E402
from communication.qr_runtime import QRRecognitionRuntime  # noqa: E402
from utils.rigid_transform import pose_to_transform  # noqa: E402


def main():
    config = app.load_config(app.CONFIG_PATH)
    ag.apply_tuning(config)
    runtime = QRRecognitionRuntime(config_path=app.CONFIG_PATH, qr_config=config)
    try:
        init = runtime.control("initialize", {})
        if not init.get("accepted"):
            print("initialize failed:", init)
            return 1
        robot = runtime._robot
        joints = [float(j) for j in robot.get_current_joint()]
        pose = [float(v) for v in robot.get_current_pose()]
        cache = app.load_tag_cache()
        if cache is None:
            print("no tag cache")
            return 1
        can, flange, rpy = app.solve_target(cache["tag_m"], cache["R"], pose[:3])
        tz = pose_to_transform(list(flange) + list(rpy))[:3, 2]
        print("target flange:", app.mm(flange), "rpy:", [round(v, 3) for v in rpy])
        seeds = [list(joints)]
        for d6 in (60.0, -60.0, 120.0, -120.0):
            s = list(joints); s[5] += d6; seeds.append(s)
        for d4 in (60.0, -60.0):
            s = list(joints); s[3] += d4; seeds.append(s)
        for s in app.FOLDED_SEEDS + app.load_seed_cache():
            seeds.append(list(s))

        cands = []
        for back in (0.16, 0.12, 0.08, 0.05):
            cands.append((f"axial {back*1000:.0f}mm", [float(v) for v in (np.asarray(flange) - back * tz)]))
        cands.append(("top", [float(v) for v in (np.asarray(flange) - 0.05 * tz + np.array([0.0, 0.0, 0.08]))]))
        cands.append(("grasp", [float(v) for v in flange]))
        for name, cand in cands:
            print(f"--- {name}: pos={app.mm(cand)}")
            for i, seed in enumerate(seeds):
                tag = ("cur" if i == 0 else f"s{i}")
                sol = ag.ik_solution(robot, cand + list(rpy), 1, seed)
                if sol is None:
                    print(f"  seed {tag}: IK None")
                    continue
                fk = robot.arm.rm_algo_forward_kinematics(sol, 1)
                ferr = float(np.linalg.norm(np.array(fk[:3]) - np.array(cand)))
                print(f"  seed {tag}: J2={sol[1]:.1f} fk={ferr*1000:.1f}mm sol={[round(v,1) for v in sol]}")
        return 0
    finally:
        try:
            runtime.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
