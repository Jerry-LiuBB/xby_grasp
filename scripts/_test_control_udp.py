"""夹爪/灯光 UDP2CAN 上报自检（现场电脑无法使用 CAN 时使用）。

用法：
  python scripts/_test_control_udp.py                     # 使用 system.json 的 control_udp 配置
  python scripts/_test_control_udp.py --host 192.168.1.141 --port 4001
  python scripts/_test_control_udp.py --listen-port 9100  # 同时监听网关回传的 0x3B7 反馈

自检顺序：连接即上报 → 夹爪张开 → 停止 → 闭合 → 停止 → 灯光开 → 灯光关 → 断开补发停止。
每发一帧都会打印 13 字节 UDP2CAN 报文，便于和 UDP2CAN 网关日志对照。
"""
import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from communication.control_udp import ControlUdpDevice  # noqa: E402
from config.config import CONTROL_UDP_CONFIG  # noqa: E402
from gripper.gripper import Gripper  # noqa: E402


class DebugUdpDevice(ControlUdpDevice):
    def _send_state(self):
        frame = self.current_frame()
        super()._send_state()
        print(
            f"UDP -> {self.config['host']}:{self.config['port']} "
            f"{frame.hex(' ').upper()}  "
            f"(gripper={self._gripper_code} light={self._light_code})"
        )


def parse_args():
    parser = argparse.ArgumentParser(description="Manual control UDP self test")
    parser.add_argument("--host", default=CONTROL_UDP_CONFIG.get("host"))
    parser.add_argument("--port", type=int, default=CONTROL_UDP_CONFIG.get("port"))
    parser.add_argument("--listen-port", type=int, default=CONTROL_UDP_CONFIG.get("local_port", 0))
    parser.add_argument("--period", type=float, default=CONTROL_UDP_CONFIG.get("send_period_s", 0.2))
    parser.add_argument("--connect-only", action="store_true", help="只连接并周期上报，不执行开合")
    return parser.parse_args()


def main():
    args = parse_args()
    config = dict(CONTROL_UDP_CONFIG)
    config.update({"enabled": True, "host": args.host, "port": args.port,
                   "local_port": args.listen_port, "send_period_s": args.period})
    device = DebugUdpDevice(config)
    if not device.connect():
        raise SystemExit("UDP 连接失败")
    print(f"UDP 已连接：{args.host}:{args.port}，上报周期 {args.period}s")
    try:
        if args.connect_only:
            while True:
                time.sleep(1.0)
                print("反馈:", device.get_feedback())
        gripper = Gripper(device)
        print("夹爪张开...")
        gripper.open()
        time.sleep(0.5)
        print("夹爪闭合...")
        gripper.close()
        time.sleep(0.5)
        print("灯光打开...")
        device.set_light(True)
        time.sleep(0.5)
        print("灯光关闭...")
        device.set_light(False)
        time.sleep(0.5)
        print("反馈:", device.get_feedback())
    except KeyboardInterrupt:
        pass
    finally:
        device.disconnect()
        print("已断开（已补发 gripper=3 停止）")


if __name__ == "__main__":
    main()
