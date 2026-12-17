"""无界面执行一次 识别+抓取（操作员明确要求后使用）。"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import auto_grasp as ag  # noqa: E402
import grasp_preview_app as app  # noqa: E402
from communication.qr_runtime import QRRecognitionRuntime  # noqa: E402


def main():
    config = app.load_config(app.CONFIG_PATH)
    ag.apply_tuning(config)
    ag.RECOGNIZE_TIMEOUT_MS = max(int(ag.RECOGNIZE_TIMEOUT_MS), 30000)
    runtime = QRRecognitionRuntime(config_path=app.CONFIG_PATH, qr_config=config)
    try:
        init = runtime.control("initialize", {})
        if not init.get("accepted"):
            print("initialize failed:", init)
            return 1
        robot = runtime._robot
        app.load_calibration(runtime)
        app.run_once(runtime, robot, config, True, print)
        return 0
    finally:
        try:
            runtime.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
