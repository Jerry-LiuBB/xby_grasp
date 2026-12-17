"""Run one QR recognition/grasp cycle without the MQTT service.

This is the fastest acceptance test after calibration:

    python scripts/run_grasp_once.py --target-id CAN_A
    python scripts/run_grasp_once.py --target-id CAN_A --recognize-only
"""

import argparse
import json
import os
import sys
import uuid

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import DEFAULT_QR_CONFIG


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qr-config", default=str(DEFAULT_QR_CONFIG))
    parser.add_argument("--target-id", help="QR payload, e.g. CAN_A")
    parser.add_argument("--timeout-ms", type=int, default=60000)
    parser.add_argument("--recognize-only", action="store_true", help="Locate the can without moving the arm")
    args = parser.parse_args()

    runtime = QRRecognitionRuntime(config_path=args.qr_config)
    try:
        init = runtime.control("initialize", {})
        print(json.dumps(init, ensure_ascii=False, indent=2))
        if not init.get("accepted"):
            return 1

        request = {
            "task_id": f"once-{uuid.uuid4()}",
            "target_id": args.target_id,
            "timeout_ms": args.timeout_ms,
        }
        result = runtime.recognize(request) if args.recognize_only else runtime.grasp(request)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result.get("success") else 1
    finally:
        runtime.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
