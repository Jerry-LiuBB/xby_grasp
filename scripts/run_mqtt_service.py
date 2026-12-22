import argparse
import logging
import os
import signal
import sys

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from communication import TargetRecognitionMqttService
from config.config import MODE_CONFIG, MQTT_CONFIG
from utils.qr_grasp import DEFAULT_QR_CONFIG


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run target recognition MQTT service")
    parser.add_argument("--host", default=MQTT_CONFIG["host"], help="MQTT broker host")
    parser.add_argument("--port", type=int, default=MQTT_CONFIG["port"], help="MQTT broker port")
    parser.add_argument("--module-id", default=MQTT_CONFIG["module_id"], help="Target recognition module id")
    parser.add_argument(
        "--runtime",
        choices=["mock", "hardware"],
        default="mock",
        help="mock: hardware-free runtime for frontend联调; hardware: real RealMan arm and vision pipeline",
    )
    parser.add_argument("--log-level", default="INFO", help="Python logging level")
    parser.add_argument("--vision", choices=["qr", "model"], default="qr", help="Real hardware vision backend")
    parser.add_argument("--qr-config", default=str(DEFAULT_QR_CONFIG), help="QR geometry and hand-eye calibration JSON")
    return parser.parse_args()


def build_runtime(args: argparse.Namespace):
    if args.runtime == "hardware":
        if args.vision == "qr":
            # Same pipeline as scripts/grasp_preview_app.py: median QR
            # recognition, operator-verified grasp geometry, seeded IK and
            # joint-walk / 10 mm line entry.
            from communication.qr_runtime import QRPreviewRuntime

            return QRPreviewRuntime(config_path=args.qr_config, mode_config=MODE_CONFIG)
        from communication.hardware_runtime import HardwareRecognitionRuntime

        return HardwareRecognitionRuntime(mode_config=MODE_CONFIG)
    from communication.mock_runtime import MockRecognitionRuntime

    return MockRecognitionRuntime(mode_config=MODE_CONFIG)


def main() -> None:
    args = parse_args()
    logging.basicConfig(
        level=getattr(logging, args.log_level.upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config = dict(MQTT_CONFIG)
    config.update({"host": args.host, "port": args.port, "module_id": args.module_id})
    runtime = build_runtime(args)
    service = TargetRecognitionMqttService(config, runtime=runtime)

    def _handle_shutdown(signum, frame):
        raise KeyboardInterrupt

    for sig_name in ("SIGTERM", "SIGHUP"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            try:
                signal.signal(sig, _handle_shutdown)
            except (ValueError, OSError):
                pass
    try:
        service.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
