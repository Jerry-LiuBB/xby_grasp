"""手动控制 CAN 自检（USBCANFD-200U，0x204 控制帧 / 0x3B7 反馈）。

用法：
  python scripts/_test_control_can.py            # 张开 → 停止 → 闭合 → 停止 → 灯光开/关
  python scripts/_test_control_can.py --connect  # 只连总线并打印反馈
  python scripts/_test_control_can.py --light    # 只切灯光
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

from communication.control_can import ControlCanDevice  # noqa: E402
from config.config import CONTROL_CAN_CONFIG  # noqa: E402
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
        libpath=libpath,
        configs=[{"bitrate": int(cfg["bitrate"]),
                  "dbitrate": int(cfg["data_bitrate"]),
                  "resistance": int(cfg.get("resistance", 1))}],
    )


def make_device():
    cfg = dict(CONTROL_CAN_CONFIG)
    cfg["libpath"] = os.environ.get(
        "ZLG_LIBPATH",
        os.path.join(ROOT, ".pydeps_cam", "zlgcan_library") + os.sep,
    )
    return ControlCanDevice(cfg, bus_factory=zlg_bus_factory)


def report(device, label):
    feedback = device.get_feedback()
    print(f"  {label} feedback: {feedback}")


def main():
    connect_only = "--connect" in sys.argv
    light_only = "--light" in sys.argv
    device = make_device()
    print(f"connecting USBCANFD-200U (0x{device.config['control_id']:03X} / "
          f"0x{device.config['feedback_id']:03X}, {device.config['bitrate']} bps, fd={device.config['fd']})...")
    device.connect()
    bus = device._bus
    if hasattr(bus, "dev_info") and bus.dev_info is not None:
        print("device info:", bus.dev_info)
    gripper = Gripper(device)
    time.sleep(0.2)
    report(device, "initial")

    if connect_only:
        print("connect-only: no command sent")
        device.disconnect()
        return 0

    try:
        if not light_only:
            print("OPEN: 0x204 Byte0 = 0x1 ...")
            gripper.open()
            report(device, "after open")
            time.sleep(1.0)
            print("CLOSE: 0x204 Byte0 = 0x2 ...")
            gripper.close()
            report(device, "after close")
            time.sleep(1.0)

        print("LIGHT ON: 0x204 Byte1 = 0x1 ...")
        device.set_light(True)
        time.sleep(0.5)
        report(device, "after light on")
        print("LIGHT OFF: 0x204 Byte1 = 0x0 ...")
        device.set_light(False)
        time.sleep(0.5)
        report(device, "after light off")
        print("done")
    finally:
        try:
            gripper.stop()
        except Exception:
            pass
        device.disconnect()
        print("bus closed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
