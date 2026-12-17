"""Live QR preview with the local camera/SDK dependency folder.

Usage:
    python scripts/preview_camera.py
    python scripts/preview_camera.py --qr-config config/qr_grasp.local.json
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEPS = os.path.join(ROOT, ".pydeps_cam")

if os.path.isdir(DEPS):
    sys.path.insert(0, DEPS)
sys.path.insert(0, ROOT)

MAIN = os.path.join(ROOT, "main.py")
args = sys.argv[1:]
if "--qr-config" not in args:
    args += ["--qr-config", os.path.join(ROOT, "config", "qr_grasp.local.json")]
sys.argv = [MAIN] + args

import runpy

runpy.run_path(MAIN, run_name="__main__")
