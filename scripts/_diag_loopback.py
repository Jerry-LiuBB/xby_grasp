"""回环测试：SelfReception 模式验证适配器与代码路径（无需外部应答）。"""
import ctypes
import os
import time

ZCAN_DIR = r"C:\Program Files (x86)\ZCANPRO"
os.environ["PATH"] = ZCAN_DIR + os.pathsep + os.environ.get("PATH", "")
os.chdir(ZCAN_DIR)


class ChlCfg(ctypes.Structure):
    _fields_ = [("can_type", ctypes.c_uint), ("acc_code", ctypes.c_uint),
                ("acc_mask", ctypes.c_uint), ("timing0", ctypes.c_uint),
                ("timing1", ctypes.c_uint), ("brp", ctypes.c_uint),
                ("filter", ctypes.c_ubyte), ("mode", ctypes.c_ubyte),
                ("pad", ctypes.c_ushort), ("reserved", ctypes.c_uint)]


class FdTx(ctypes.Structure):
    _fields_ = [("can_id", ctypes.c_uint), ("can_len", ctypes.c_ubyte),
                ("flags", ctypes.c_ubyte), ("channel", ctypes.c_ubyte),
                ("res", ctypes.c_ubyte), ("data", ctypes.c_ubyte * 64),
                ("tx_mode", ctypes.c_uint)]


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
dll.ZCAN_TransmitFD.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
dll.ZCAN_TransmitFD.restype = ctypes.c_uint
dll.ZCAN_ReceiveFD.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint, ctypes.c_int]
dll.ZCAN_ReceiveFD.restype = ctypes.c_uint
dll.ZCAN_ResetCAN.argtypes = [ctypes.c_uint]

dev = dll.ZCAN_OpenDevice(41, 0, 0)
print("dev:", hex(dev))
for path, val in (("0/initenal_resistance", 1), ("0/protocol", 1),
                  ("0/canfd_abit_baud_rate", 1000000), ("0/canfd_dbit_baud_rate", 5000000)):
    v = ctypes.c_uint(val)
    print(f"  {path} -> {dll.ZCAN_SetValue(dev, path.encode(), ctypes.byref(v))}")
cfg = ChlCfg(can_type=1, acc_code=0, acc_mask=0xFFFFFFFF, timing0=0,
             timing1=0, brp=0, filter=0xFF, mode=0)
chl = dll.ZCAN_InitCAN(dev, 0, ctypes.byref(cfg))
print("chl:", hex(chl), "start:", dll.ZCAN_StartCAN(chl))

f = FdTx(can_id=0x123, can_len=4, flags=0x01, channel=0, res=0, tx_mode=2)
f.data[0], f.data[1], f.data[2], f.data[3] = 0xDE, 0xAD, 0xBE, 0xEF
ret = dll.ZCAN_TransmitFD(chl, ctypes.byref(f), 1)
print("loopback TX ret:", ret)
time.sleep(0.2)
buf = (FdRx * 4)()
n = dll.ZCAN_ReceiveFD(chl, buf, 4, 200)
print("loopback RX n =", n)
for i in range(n):
    d = bytes(buf[i].data[:buf[i].can_len])
    print(f"  RX: id=0x{buf[i].can_id:03X} data={d.hex(' ')}")
dll.ZCAN_ResetCAN(chl)
