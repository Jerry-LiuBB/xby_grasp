"""Run scripts/run_grasp_once.py with the local camera/SDK dependency folder.

This machine's embedded Python ignores PYTHONPATH, so the local ``.pydeps_cam``
folder (pyrealsense2 and Robotic_Arm) is inserted explicitly.  It is a thin
launcher; all options are identical to run_grasp_once.py.
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEPS = os.path.join(ROOT, ".pydeps_cam")

if os.path.isdir(DEPS):
    sys.path.insert(0, DEPS)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))

import run_grasp_once


if __name__ == "__main__":
    raise SystemExit(run_grasp_once.main())
