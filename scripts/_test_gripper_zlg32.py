"""夹爪 CAN 测试 - 32 位 ctypes 直调 ZCANPRO 自带 zlgcan.dll。

用 ZCANPRO 自带的 32 位 python38 运行（其 zlgcan.dll/kerneldlls 也是 32 位、
版本严格配套）：
  "C:\\Program Files (x86)\\ZCANPRO\\python38\\python.exe" scripts\\_test_gripper_zlg32.py

流程：OpenDevice -> SetValue(内阻/协议/波特率) -> InitCAN -> StartCAN
      -> 握手 -> 速度模式 -> 张开1.5s -> 停 -> 闭合1.5s -> 停 -> 张开 -> 停
"""
import ctypes
import ctypes.wintypes as wt
import os
import sys
import time

ZCAN_DIR = r"C:\Program Files (x86)\ZCANPRO"
os.environ["PATH"] = ZCAN_DIR + os.pathsep + os.environ.get("PATH", "")
os.chdir(ZCAN_DIR)  # kerneldlls 相对定位兜底

DEV_TYPE_USBCANFD_200U = 41
CHANNEL = 0
ABIT = 1_000_000
DBIT = 5_000_000

CMD_ID = 0x001
ACK_ID = 0x101
SPD_ID = 0x301
FB_ID = 0x501
RAW_PER_RPM = 500.0


def zlg(path=None):
    dll = ctypes.WinDLL(path or os.path.join(ZCAN_DIR, "zlgcan.dll"))
    dll.ZCAN_OpenDevice.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_uint]
    dll.ZCAN_OpenDevice.restype = ctypes.c_uint
    dll.ZCAN_CloseDevice.argtypes = [ctypes.c_uint]
    dll.ZCAN_SetValue.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_void_p]
    dll.ZCAN_SetValue.restype = ctypes.c_uint
    dll.ZCAN_InitCAN.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p]
    dll.ZCAN_InitCAN.restype = ctypes.c_uint
    dll.ZCAN_StartCAN.argtypes = [ctypes.c_uint]
    dll.ZCAN_StartCAN.restype = ctypes.c_uint
    dll.ZCAN_ResetCAN.argtypes = [ctypes.c_uint]
    dll.ZCAN_ResetCAN.restype = ctypes.c_uint
    dll.ZCAN_ReceiveFD.argtypes = [ctypes.c_uint, ctypes.c_void_p,
                                   ctypes.c_uint, ctypes.c_int]
    dll.ZCAN_ReceiveFD.restype = ctypes.c_uint
    dll.ZCAN_TransmitFD.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
    dll.ZCAN_TransmitFD.restype = ctypes.c_uint
    dll.ZCAN_GetReceiveNum.argtypes = [ctypes.c_uint, ctypes.c_ubyte]
    dll.ZCAN_GetReceiveNum.restype = ctypes.c_uint
    return dll


# ZCanChlCfg (FD): can_type, acc_code, acc_mask, timing0, timing1, brp,
#                  filter, mode, pad, reserved  -> 32 bytes
class ChlCfg(ctypes.Structure):
    _fields_ = [
        ("can_type", ctypes.c_uint),
        ("acc_code", ctypes.c_uint),
        ("acc_mask", ctypes.c_uint),
        ("timing0", ctypes.c_uint),
        ("timing1", ctypes.c_uint),
        ("brp", ctypes.c_uint),
        ("filter", ctypes.c_ubyte),
        ("mode", ctypes.c_ubyte),
        ("pad", ctypes.c_ushort),
        ("reserved", ctypes.c_uint),
    ]


# ZCanFrameTx<64> (FD): can_id, len, flags, channel, res, data[64], tx_mode
class FdTx(ctypes.Structure):
    _fields_ = [
        ("can_id", ctypes.c_uint),
        ("can_len", ctypes.c_ubyte),
        ("flags", ctypes.c_ubyte),
        ("channel", ctypes.c_ubyte),
        ("res", ctypes.c_ubyte),
        ("data", ctypes.c_ubyte * 64),
        ("tx_mode", ctypes.c_uint),
    ]


class FdRx(ctypes.Structure):
    _fields_ = [
        ("can_id", ctypes.c_uint),
        ("can_len", ctypes.c_ubyte),
        ("flags", ctypes.c_ubyte),
        ("channel", ctypes.c_ubyte),
        ("res", ctypes.c_ubyte),
        ("data", ctypes.c_ubyte * 64),
        ("timestamp", ctypes.c_ulonglong),
    ]


def make_frame(can_id, data, brs=True):
    f = FdTx()
    f.can_id = can_id
    f.can_len = len(data)
    f.flags = 0x01 if brs else 0x00  # BRS: 数据段用 5Mbps
    f.channel = CHANNEL
    for i, b in enumerate(data):
        f.data[i] = b
    f.tx_mode = 0
    return f


def set_value(dll, dev, path, value):
    v = ctypes.c_uint(value)
    ret = dll.ZCAN_SetValue(dev, path.encode(), ctypes.byref(v))
    print(f"  SetValue {path} = {value} -> ret {ret}")
    return ret


def pump_rx(dll, chl, seconds=0.0, tag="", mode="canfd"):
    """收一段时间并打印反馈帧。"""
    recv = dll.ZCAN_ReceiveFD if mode == "canfd" else dll.ZCAN_Receive
    t0 = time.time()
    n = 0
    while time.time() - t0 < seconds:
        buf = (FdRx * 16)()
        cnt = recv(chl, buf, 16, 50)
        for i in range(cnt):
            f = buf[i]
            d = bytes(f.data[:f.can_len])
            print(f"  RX{tag}: id=0x{f.can_id:03X} len={f.can_len} data={d.hex(' ')}")
            n += 1
    return n


def tx(dll, chl, frame, mode):
    if mode == "canfd":
        return dll.ZCAN_TransmitFD(chl, ctypes.byref(frame), 1)
    return dll.ZCAN_Transmit(chl, ctypes.byref(frame), 1)


def send_speed_rpm(dll, chl, rpm, seconds, mode):
    raw = int(round(rpm * RAW_PER_RPM)) & 0xFFFFFFFF
    data = raw.to_bytes(4, "little")
    frame = make_frame(SPD_ID, data)
    t0 = time.time()
    while time.time() - t0 < seconds:
        ret = tx(dll, chl, frame, mode)
        if ret != 1:
            print(f"  TX failed ret={ret}")
            break
        time.sleep(0.02)
    tx(dll, chl, make_frame(SPD_ID, (0).to_bytes(4, "little")), mode)


def open_channel(dll, dev, ch):
    """配置并启动指定通道。先试 CANFD-ISO，再试经典 CAN。返回 (chl, mode)。"""
    # CANFD-ISO 模式
    set_value(dll, dev, f"{ch}/initenal_resistance", 1)
    set_value(dll, dev, f"{ch}/protocol", 1)          # CANFD ISO
    set_value(dll, dev, f"{ch}/canfd_abit_baud_rate", ABIT)
    set_value(dll, dev, f"{ch}/canfd_dbit_baud_rate", DBIT)
    cfg = ChlCfg(can_type=1, acc_code=0, acc_mask=0xFFFFFFFF,
                 timing0=0, timing1=0, brp=0, filter=0xFF, mode=0)
    chl = dll.ZCAN_InitCAN(dev, ch, ctypes.byref(cfg))
    if chl and dll.ZCAN_StartCAN(chl) == 1:
        probe = make_frame(CMD_ID, bytes([0x02, 0x49, 0x00]))
        if dll.ZCAN_TransmitFD(chl, ctypes.byref(probe), 1) == 1:
            print(f"  CH{ch}: CANFD TX probe OK, handle = 0x{chl:08X}")
            return chl, "canfd"
    if chl:
        dll.ZCAN_ResetCAN(chl)

    # 经典 CAN 1Mbps（USBCANFD 系列仲裁率仍用 canfd_abit_baud_rate）
    set_value(dll, dev, f"{ch}/initenal_resistance", 1)
    set_value(dll, dev, f"{ch}/protocol", 0)          # classic CAN
    set_value(dll, dev, f"{ch}/canfd_abit_baud_rate", ABIT)
    cfg = ChlCfg(can_type=0, acc_code=0, acc_mask=0xFFFFFFFF,
                 timing0=0, timing1=0, brp=0, filter=0xFF, mode=0)
    chl = dll.ZCAN_InitCAN(dev, ch, ctypes.byref(cfg))
    if chl and dll.ZCAN_StartCAN(chl) == 1:
        f = FdTx()
        f.can_id = CMD_ID
        f.can_len = 3
        f.channel = ch
        f.data[0], f.data[1], f.data[2] = 0x02, 0x49, 0x00
        f.tx_mode = 0
        if dll.ZCAN_Transmit(chl, ctypes.byref(f), 1) == 1:
            print(f"  CH{ch}: CLASSIC TX probe OK, handle = 0x{chl:08X}")
            return chl, "classic"
        dll.ZCAN_ResetCAN(chl)
    return None, None


def main():
    dll = zlg()
    print(f"open device type={DEV_TYPE_USBCANFD_200U} index=0 ...")
    dev = dll.ZCAN_OpenDevice(DEV_TYPE_USBCANFD_200U, 0, 0)
    if not dev:
        print("ZCAN_OpenDevice failed")
        return 1
    print(f"  device handle = 0x{dev:08X}")

    chl = mode = None
    for ch in (0, 1):
        print(f"trying CH{ch} ...")
        chl, mode = open_channel(dll, dev, ch)
        if chl is not None:
            break
    if chl is None:
        print("no channel can transmit; check wiring/termination/baud")
        dll.ZCAN_CloseDevice(dev)
        return 1

    try:
        # 握手：关 IAP + 进入速度模式
        for name, data in (("close IAP", bytes([0x02, 0x49, 0x00])),
                           ("speed mode", bytes([0x02, 0x30, 0x02]))):
            f = make_frame(CMD_ID, data)
            ret = tx(dll, chl, f, mode)
            print(f"handshake {name}: TX ret={ret}")
            pump_rx(dll, chl, 0.3, " ack", mode)
            if ret != 1:
                raise RuntimeError("handshake TX failed")
        print(f"handshake OK (mode={mode})")

        print("OPEN +30rpm 1.5s ...")
        send_speed_rpm(dll, chl, 30, 1.5, mode)
        pump_rx(dll, chl, 0.5, " fb", mode)
        time.sleep(1.0)
        print("CLOSE -30rpm 1.5s ...")
        send_speed_rpm(dll, chl, -30, 1.5, mode)
        pump_rx(dll, chl, 0.5, " fb", mode)
        time.sleep(1.0)
        print("OPEN +30rpm 1.5s ...")
        send_speed_rpm(dll, chl, 30, 1.5, mode)
        print("done; fingers left OPEN")
    finally:
        dll.ZCAN_ResetCAN(chl)
        dll.ZCAN_CloseDevice(dev)
        print("bus closed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

