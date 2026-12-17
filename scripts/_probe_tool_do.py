r"""末端工具 DO 输出直测：连接机械臂 -> 工具端 DO1 输出高 2s -> 拉低。

打印每一步的 SDK 返回码（0=成功），并读回工具端 IO 状态。

  & "C:\Users\lamont\Pictures\python-runtime\python.exe" scripts\_probe_tool_do.py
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
        print("CONNECT FAIL: rm_create_robot_arm")
        return
    print(f"connected: handle id={handle.id}")

    try:
        # 读当前工具端 IO 状态
        try:
            ret = arm.rm_get_tool_io_state()
            print(f"rm_get_tool_io_state -> {ret}")
        except Exception as exc:
            print(f"rm_get_tool_io_state error: {exc}")

        # 工具端电源输出电压等级（0=0V 1=5V 2=12V 3=24V），DO 高电平电压跟随该配置
        try:
            code, voltage = arm.rm_get_tool_voltage()
            print(f"rm_get_tool_voltage -> code={code} voltage_type={voltage} (0=0V 1=5V 2=12V 3=24V)")
        except Exception as exc:
            print(f"rm_get_tool_voltage error: {exc}")

        try:
            ret = arm.rm_set_tool_voltage(3)
            print(f"rm_set_tool_voltage(24V) -> {ret}")
            time.sleep(0.5)
            code, voltage = arm.rm_get_tool_voltage()
            print(f"rm_get_tool_voltage (after) -> code={code} voltage_type={voltage}")
        except Exception as exc:
            print(f"rm_set_tool_voltage error: {exc}")

        for io_num in (1, 2):
            ret = arm.rm_set_tool_do_state(io_num, 1)
            print(f"rm_set_tool_do_state(DO{io_num}, HIGH) -> {ret}")
            time.sleep(2.0)
            ret = arm.rm_set_tool_do_state(io_num, 0)
            print(f"rm_set_tool_do_state(DO{io_num}, LOW)  -> {ret}")
            time.sleep(0.5)

        try:
            ret = arm.rm_get_tool_io_state()
            print(f"rm_get_tool_io_state (after) -> {ret}")
        except Exception as exc:
            print(f"rm_get_tool_io_state error: {exc}")
    finally:
        arm.rm_delete_robot_arm()
        print("disconnected")


if __name__ == "__main__":
    main()
