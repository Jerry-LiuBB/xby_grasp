"""发送方式诊断：TransmitFD(两种flags) vs Transmit(classic)。"""
import ctypes
import os
import time

ZCAN_DIR = r"C:\Program Files (x86)\ZCANPRO"
os.environ["PATH"] = ZCAN_DIR + os.pathsep + os.environ.get("PATH", "")
os.chdir(ZCAN_DIR)


def zlg():
    dll = ctypes.WinDLL(os.path.join(ZCAN_DIR, "zlgcan.dll"))
    dll.ZCAN_OpenDevice.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_uint]
    dll.ZCAN_OpenDevice.restype = ctypes.c_uint
    dll.ZCAN_SetValue.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_void_p]
    dll.ZCAN_InitCAN.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p]
    dll.ZCAN_InitCAN.restype = ctypes.c_uint
    dll.ZCAN_StartCAN.argtypes = [ctypes.c_uint]
    dll.ZCAN_StartCAN.restype = ctypes.c_uint
    dll.ZCAN_Transmit.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
    dll.ZCAN_Transmit.restype = ctypes.c_uint
    dll.ZCAN_TransmitFD.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
    dll.ZCAN_TransmitFD.restype = ctypes.c_uint
    dll.ZCAN_GetReceiveNum.argtypes = [ctypes.c_uint, ctypes.c_ubyte]
    dll.ZCAN_GetReceiveNum.restype = ctypes.c_uint
    dll.ZCAN_ReceiveFD.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint, ctypes.c_int]
    dll.ZCAN_ReceiveFD.restype = ctypes.c_uint
    dll.ZCAN_Receive.argtypes = [ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint, ctypes.c_int]
    dll.ZCAN_Receive.restype = ctypes.c_uint
    return dll


class ChlCfg(ctypes.Structure):
    _fields_ = [
        ("can_type", ctypes.c_uint), ("acc_code", ctypes.c_uint),
        ("acc_mask", ctypes.c_uint), ("timing0", ctypes.c_uint),
        ("timing1", ctypes.c_uint), ("brp", ctypes.c_uint),
        ("filter", ctypes.c_ubyte), ("mode", ctypes.c_ubyte),
        ("pad", ctypes.c_ushort), ("reserved", ctypes.c_uint),
    ]


class FdTx(ctypes.Structure):
    _fields_ = [("can_id", ctypes.c_uint), ("can_len", ctypes.c_ubyte),
                ("flags", ctypes.c_ubyte), ("channel", ctypes.c_ubyte),
                ("res", ctypes.c_ubyte), ("data", ctypes.c_ubyte * 64),
                ("tx_mode", ctypes.c_uint)]


class ClassicTx(ctypes.Structure):
    _fields_ = [("can_id", ctypes.c_uint), ("can_len", ctypes.c_ubyte),
                ("flags", ctypes.c_ubyte), ("channel", ctypes.c_ubyte),
                ("res", ctypes.c_ubyte), ("data", ctypes.c_ubyte * 8),
                ("tx_mode", ctypes.c_uint)]


dll = zlg()
dev = dll.ZCAN_OpenDevice(41, 0, 0)
print("dev:", hex(dev))
for path, val in (("0/initenal_resistance", 1), ("0/protocol", 1),
                  ("0/canfd_abit_baud_rate", 1000000), ("0/canfd_dbit_baud_rate", 5000000)):
    v = ctypes.c_uint(val)
    print(f"  SetValue {path} -> {dll.ZCAN_SetValue(dev, path.encode(), ctypes.byref(v))}")
cfg = ChlCfg(can_type=1, acc_code=0, acc_mask=0xFFFFFFFF, timing0=0, timing1=0,
             brp=0, filter=0xFF, mode=0)
chl = dll.ZCAN_InitCAN(dev, 0, ctypes.byref(cfg))
print("chl:", hex(chl), "start:", dll.ZCAN_StartCAN(chl))

f = FdTx()
f.can_id = 0x001
f.can_len = 3
f.channel = 0
f.data[0], f.data[1], f.data[2] = 0x02, 0x49, 0x00
f.tx_mode = 0

for flags in (0x01, 0x00, 0x04):
    f.flags = flags
    ret = dll.ZCAN_TransmitFD(chl, ctypes.byref(f), 1)
    print(f"TransmitFD flags=0x{flags:02X} -> {ret}")

c = ClassicTx()
c.can_id = 0x001
c.can_len = 3
c.channel = 0
c.data[0], c.data[1], c.data[2] = 0x02, 0x49, 0x00
c.tx_mode = 0
print("Transmit (classic) ->", dll.ZCAN_Transmit(chl, ctypes.byref(c), 1))
print("rx num:", dll.ZCAN_GetReceiveNum(chl, 2), dll.ZCAN_GetReceiveNum(chl, 0))

buf = (ctypes.c_ubyte * 128)()
n = dll.ZCAN_ReceiveFD(chl, buf, 1, 100)
print("ReceiveFD n =", n)
n = dll.ZCAN_Receive(chl, buf, 1, 100)
print("Receive n =", n)

dll.ZCAN_StartCAN and dll.ZCAN_ResetCAN(chl)
ctypes.WinDLL(os.path.join(ZCAN_DIR, "zlgcan.dll")).ZCAN_CloseDevice(dev)
