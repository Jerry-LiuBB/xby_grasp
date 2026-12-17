r"""一次性清理：关闭控制器电源输出常开配置，并验证工具端电压上下电。

  & "C:\Users\lamont\Pictures\python-runtime\python.exe" scripts\_probe_power_cleanup.py
"""
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))

from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e


def main() -> None:
    from config.config import ROBOT_CONFIG

    arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
    try:
        handle = arm.rm_create_robot_arm(ROBOT_CONFIG["host"], ROBOT_CONFIG["port"])
    except TypeError:
        handle = arm.rm_create_robot_arm(ROBOT_CONFIG["host"], ROBOT_CONFIG["port"])
    if handle is None or getattr(handle, "id", -1) < 0:
        print("CONNECT FAIL")
        return
    print("connected")

    # 1) 控制器电源输出：取消常开配置并置 0V（清除之前探测留下的 24V 常开）
    ret = arm.rm_set_voltage(0, False)
    code, v = arm.rm_get_voltage()
    print(f"controller power output -> rm_set_voltage(0, off)={ret}, readback type={v}")

    # 2) 工具端电压路径验证：24V 上电 -> 读回 -> 下电
    ret = arm.rm_set_tool_voltage(3)
    code, v = arm.rm_get_tool_voltage()
    print(f"tool voltage ON  -> rm_set_tool_voltage(3)={ret}, readback type={v}")
    time.sleep(1.0)
    ret = arm.rm_set_tool_voltage(0)
    code, v = arm.rm_get_tool_voltage()
    print(f"tool voltage OFF -> rm_set_tool_voltage(0)={ret}, readback type={v}")

    arm.rm_delete_robot_arm()
    print("disconnected")


if __name__ == "__main__":
    main()
