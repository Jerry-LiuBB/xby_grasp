"""两通道诊断：分别初始化 CH0/CH1，试发，读错误状态。"""
import ctypes
import os

ZCAN_DIR = r"C:\Program Files (x86)\ZCANPRO"
os.environ["PATH"] = ZCAN_DIR + os.pathsep + os.environ.get("PATH", "")
os.chdir(ZCAN_DIR)


class ChlCfg(ctypes.Structure):
    _fields_ = [("can_type", ctypes.c_uint), ("acc_code", ctypes.c_uint),
                ("acc_mask", ctypes.c_uint), ("timing0", ctypes.c_uint),
                ("timing1", ctypes.c_uint), ("brp", ctypes.c_uint),
                ("filter", ctypes.c_ubyte), ("mode", ctypes.c_ubyte),
                ("pad", ctypes.c_ushort), ("reserved", ctypes.c_uint)]


class ClassicTx(ctypes.Structure):
    _fields_ = [("can_id", ctypes.c_uint), ("can_len", ctypes.c_ubyte),
                ("flags", ctypes.c_ubyte), ("channel", ctypes.c_ubyte),
                ("res", ctypes.c_ubyte), ("data", ctypes.c_ubyte * 8),
                ("tx_mode", ctypes.c_uint)]


class ErrInfo(ctypes.Structure):
    _fields_ = [("code", ctypes.c_uint), ("passive", ctypes.c_ubyte * 3),
                ("arbit_lost", ctypes.c_ubyte), ("reserved", ctypes.c_uint * 4)]


dll = ctypes.WinDLL(os.path.join(ZCAN_DIR, "zlgcan.dll"))
dll.ZCAN_OpenDevice.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_uint]
dll.ZCAN_OpenDevice.restype = ctypes.c_uint
dll.ZCAN_SetValue.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_void_p]
dll.ZCAN_InitCAN.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p]
dll.ZCAN_InitCAN.restype = ctypes.c_uint
dll.ZCAN_StartCAN.restype = ctypes.c_uint
dll.ZCAN_Transmit.restype = ctypes.c_uint
dll.ZCAN_ReadChannelErrInfo.argtypes = [ctypes.c_uint, ctypes.c_void_p]
dll.ZCAN_ReadChannelErrInfo.restype = ctypes.c_uint
dll.ZCAN_IsDeviceOnLine.argtypes = [ctypes.c_uint]
dll.ZCAN_IsDeviceOnLine.restype = ctypes.c_uint
dll.ZCAN_GetDeviceInf.argtypes = [ctypes.c_uint, ctypes.c_void_p]

dev = dll.ZCAN_OpenDevice(41, 0, 0)
print("dev:", hex(dev), "online:", dll.ZCAN_IsDeviceOnLine(dev))

# 设备信息 ZCAN_DEVICE_INFO: cn[40] + name[40] + hw u32 + fw[3] u32 = 96 字节
inf = (ctypes.c_ubyte * 96)()
if dll.ZCAN_GetDeviceInf(dev, inf):
    print("device inf:", bytes(inf).hex(" "))

for ch in (0, 1):
    for path, val in ((f"{ch}/initenal_resistance", 1), (f"{ch}/protocol", 1),
                      (f"{ch}/canfd_abit_baud_rate", 1000000),
                      (f"{ch}/canfd_dbit_baud_rate", 5000000)):
        v = ctypes.c_uint(val)
        dll.ZCAN_SetValue(dev, path.encode(), ctypes.byref(v))
    cfg = ChlCfg(can_type=1, acc_code=0, acc_mask=0xFFFFFFFF, timing0=0,
                 timing1=0, brp=0, filter=0xFF, mode=0)
    chl = dll.ZCAN_InitCAN(dev, ch, ctypes.byref(cfg))
    start = dll.ZCAN_StartCAN(chl)
    t = ClassicTx(can_id=0x001, can_len=3, channel=ch, flags=0, res=0, tx_mode=0)
    t.data[0], t.data[1], t.data[2] = 0x02, 0x49, 0x00
    ret = dll.ZCAN_Transmit(chl, ctypes.byref(t), 1)
    err = ErrInfo()
    ok = dll.ZCAN_ReadChannelErrInfo(chl, ctypes.byref(err))
    print(f"CH{ch}: chl=0x{chl:X} start={start} tx={ret} "
          f"errinfo={ok} code=0x{err.code:08X} "
          f"passive={list(err.passive)} arb_lost={err.arbit_lost}")
