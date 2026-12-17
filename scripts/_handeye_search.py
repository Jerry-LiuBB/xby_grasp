"""Position-only least-squares refinement of T_flange_camera translation."""
import json
import sys

import numpy as np

sys.path.insert(0, r"d:\lora_grasp")
from utils.rigid_transform import pose_to_transform, transform
from utils.qr_grasp import load_config

OBS = [
    "20261208_004939_796354", "20261208_004940_289406", "20261208_005002_055731",
    "20261208_005014_971524", "20261208_005031_272153", "20261208_005033_322111",
    "20261208_005038_092944", "20261208_005135_964709", "20261208_005234_166576",
    "20261208_005235_638902",
]
BASE = r"d:\lora_grasp\dataset\qr_observations"
config = load_config(r"d:\lora_grasp\config\qr_grasp.local.json")
T_fc = transform(config["T_flange_camera"], "T_fc")

data = []
for name in OBS:
    o = json.load(open(f"{BASE}\\{name}\\observation.json", encoding="utf-8"))
    flange = pose_to_transform(o["robot_pose"])          # tcp frame
    data.append((flange, np.asarray(o["detection"]["T_camera_marker"], dtype=float)))

def positions(t):
    """Marker positions in base for a camera translation t (3,)."""
    out = []
    for flange, marker in data:
        T = np.eye(4)
        T[:3, :3] = T_fc[:3, :3]
        T[:3, 3] = t
        out.append((flange @ T @ marker)[:3, 3])
    return np.array(out)

def cost(t):
    p = positions(t)
    return float(np.sum((p - p.mean(axis=0)) ** 2))

t = T_fc[:3, 3].copy()
print("initial t:", (t * 1000).round(2).tolist(), "mm")
# Gauss-Newton on a 3-parameter LS problem (finite differences).
for _ in range(60):
    p = positions(t)
    r = (p - p.mean(axis=0)).reshape(-1)               # residuals
    J = np.zeros((r.size, 3))
    for k in range(3):
        dt = np.zeros(3); dt[k] = 1e-5
        J[:, k] = ((positions(t + dt) - p).reshape(-1)) / 1e-5
    step, *_ = np.linalg.lstsq(J, -r, rcond=None)
    t = t + step
    if np.linalg.norm(step) < 1e-9:
        break

p = positions(t)
dev = np.linalg.norm(p - p.mean(axis=0), axis=1) * 1000
print("refined t:", (t * 1000).round(2).tolist(), "mm")
print(f"residual: mean={dev.mean():.1f} mm  max={dev.max():.1f} mm")
print("mean marker position:", p.mean(axis=0).round(4).tolist())

R_final = np.eye(4)
R_final[:3, :3] = T_fc[:3, :3]
R_final[:3, 3] = t
print()
print("T_flange_camera (position-calibrated):")
for row in R_final:
    print("  ", [round(float(v), 6) for v in row])
