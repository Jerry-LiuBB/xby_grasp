"""夹爪 CAN 测试（ZLG USBCANFD-200U）。

用法：
  python scripts/_test_gripper_can.py            # 握手 + 张开 → 停 → 闭合 → 停
  python scripts/_test_gripper_can.py --connect  # 只握手不发运动指令
"""
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, ROOT)

# zlgcan.dll 用 LoadLibraryA（标准搜索顺序）加载，其依赖 MSVCR/MSVCP120 只能
# 通过 PATH 找到——把库目录前置到 PATH（必须在创建 ZCanBus 之前执行）。
_ZLG_LIB = os.path.join(ROOT, ".pydeps_cam", "zlgcan_library")
os.environ["PATH"] = os.pathsep.join([_ZLG_LIB,
                                      os.path.join(_ZLG_LIB, "windows", "x86_64"),
                                      os.environ.get("PATH", "")])

from communication.gripper_can import CanSpeedMotor  # noqa: E402
from gripper.gripper import Gripper  # noqa: E402


def zlg_bus_factory(cfg):
    from zlgcan import ZCanBus, ZCANDeviceType
    libpath = cfg.get("libpath")
    os.add_dll_directory(libpath)   # 让 zlgcan.dll 及其依赖（VC++2013 运行库）可被找到
    os.add_dll_directory(os.path.join(libpath, "windows", "x86_64"))
    return ZCanBus(
        channel=cfg.get("channel", 0),
        device_type=ZCANDeviceType.ZCAN_USBCANFD_200U,
        device_index=0,
        libpath=cfg.get("libpath", "library/"),
        configs=[{"bitrate": int(cfg["bitrate"]),
                  "dbitrate": int(cfg["data_bitrate"]),
                  "resistance": 1}],
    )


def make_motor():
    cfg = {
        "command_id": 0x001,
        "ack_id": 0x101,
        "speed_id": 0x301,
        "feedback_id": 0x501,
        "bitrate": 1_000_000,
        "data_bitrate": 5_000_000,
        "fd": True,
        "raw_per_rpm": 500.0,
        "command_period_s": 0.02,
        "handshake_timeout_s": 1.0,
        "receive_timeout_s": 0.1,
        "stop_hold_s": 0.1,
        "channel": 0,
        "libpath": os.environ.get("ZLG_LIBPATH",
                                  os.path.join(ROOT, ".pydeps_cam", "zlgcan_library") + os.sep),
    }
    return CanSpeedMotor(cfg, bus_factory=zlg_bus_factory)


def main():
    connect_only = "--connect" in sys.argv
    motor = make_motor()
    print("connecting USBCANFD-200U (arbitration 1Mbps / data 5Mbps)...")
    motor.connect()
    print("handshake OK (IAP closed + speed mode selected)")
    bus = motor._bus
    if hasattr(bus, "dev_info") and bus.dev_info is not None:
        print("device info:", bus.dev_info)
    gripper = Gripper(motor)

    fb = gripper.get_feedback()
    print("initial feedback:", fb)
    if connect_only:
        print("connect-only: no motion commanded")
        return 0

    try:
        print("OPEN: +30rpm for 1.5s ...")
        gripper.open()
        fb = gripper.get_feedback()
        print("  feedback after open:", fb)
        time.sleep(1.0)
        print("CLOSE: -30rpm for 1.5s ...")
        gripper.close()
        fb = gripper.get_feedback()
        print("  feedback after close:", fb)
        time.sleep(1.0)
        print("OPEN again: +30rpm for 1.5s ...")
        gripper.open()
        time.sleep(0.5)
        gripper.stop()
        print("done; fingers left OPEN")
    finally:
        try:
            motor.stop()
        except Exception:
            pass
        motor.disconnect()
        print("bus closed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
