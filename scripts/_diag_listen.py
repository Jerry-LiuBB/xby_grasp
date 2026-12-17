"""被动监听：两个通道各听 N 秒，打印收到的所有帧。"""
import ctypes
import os
import sys
import time

ZCAN_DIR = r"C:\Program Files (x86)\ZCANPRO"
SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
os.environ["PATH"] = ZCAN_DIR + os.pathsep + os.environ.get("PATH", "")
os.chdir(ZCAN_DIR)


class ChlCfg(ctypes.Structure):
    _fields_ = [("can_type", ctypes.c_uint), ("acc_code", ctypes.c_uint),
                ("acc_mask", ctypes.c_uint), ("timing0", ctypes.c_uint),
                ("timing1", ctypes.c_uint), ("brp", ctypes.c_uint),
                ("filter", ctypes.c_ubyte), ("mode", ctypes.c_ubyte),
                ("pad", ctypes.c_ushort), ("reserved", ctypes.c_uint)]


class FdRx(ctypes.Structure):
    _fields_ = [("can_id", ctypes.c_uint), ("can_len", ctypes.c_ubyte),
                ("flags", ctypes.c_ubyte), ("channel", ctypes.c_ubyte),
                ("res", ctypes.c_ubyte), ("data", ctypes.c_ubyte * 64),
                ("timestamp", ctypes.c_ulonglong)]


dll = ctypes.WinDLL(os.path.join(ZCAN_DIR, "zlgcan.dll"))
dll.ZCAN_OpenDevice.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_uint]
dll.ZCAN_OpenDevice.restype = ctypes.c_uint
dll.ZCAN_SetValue.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_void_p]
dll.ZCAN_InitCAN.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p]
dll.ZCAN_InitCAN.restype = ctypes.c_uint
dll.ZCAN_StartCAN.restype = ctypes.c_uint
for api in ("ZCAN_ReceiveFD",):
    getattr(dll, api).argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint, ctypes.c_int]
    getattr(dll, api).restype = ctypes.c_uint
dll.ZCAN_ResetCAN.argtypes = [ctypes.c_uint]

dev = dll.ZCAN_OpenDevice(41, 0, 0)
chls = {}
for ch in (0, 1):
    v = ctypes.c_uint(1)
    dll.ZCAN_SetValue(dev, f"{ch}/initenal_resistance".encode(), ctypes.byref(v))
    v2 = ctypes.c_uint(1)
    dll.ZCAN_SetValue(dev, f"{ch}/protocol".encode(), ctypes.byref(v2))
    v3 = ctypes.c_uint(1000000)
    dll.ZCAN_SetValue(dev, f"{ch}/canfd_abit_baud_rate".encode(), ctypes.byref(v3))
    v4 = ctypes.c_uint(5000000)
    dll.ZCAN_SetValue(dev, f"{ch}/canfd_dbit_baud_rate".encode(), ctypes.byref(v4))
    # mode=1 监听只收不发
    cfg = ChlCfg(can_type=1, acc_code=0, acc_mask=0xFFFFFFFF, timing0=0,
                 timing1=0, brp=0, filter=0xFF, mode=1)
    chl = dll.ZCAN_InitCAN(dev, ch, ctypes.byref(cfg))
    dll.ZCAN_StartCAN(chl)
    chls[ch] = chl

print(f"listening {SECONDS}s on CH0+CH1 ...")
t0 = time.time()
total = 0
while time.time() - t0 < SECONDS:
    for ch, chl in chls.items():
        buf = (FdRx * 32)()
        n = dll.ZCAN_ReceiveFD(chl, buf, 32, 20)
        for i in range(n):
            f = buf[i]
            d = bytes(f.data[:f.can_len])
            print(f"CH{ch}: id=0x{f.can_id:03X} len={f.can_len} data={d.hex(' ')}")
            total += 1
print(f"done; total {total} frames")
for chl in chls.values():
    dll.ZCAN_ResetCAN(chl)
