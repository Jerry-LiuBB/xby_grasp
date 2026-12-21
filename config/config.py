"""Central configuration for the whole project.

所有可配置参数集中在 ``config/system.json``，本文件只负责加载并导出为模块常量，
各业务模块继续 ``from config.config import XXX_CONFIG`` 即可。

修改 ``system.json`` 后需重启服务生效；唯一的例外是 ``manual_joint`` 段
（手动关节目标角），它由 ``load_joint_target`` 在每次请求时重新读取。

路径类字段（键名以 ``_path`` / ``_dir`` / ``_file`` 结尾）写相对项目根目录的
相对路径，加载时自动转换为绝对路径，便于换机部署。
"""

import json
import os

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SYSTEM_CONFIG_PATH = os.path.join(PROJECT_ROOT, "config", "system.json")

_PATH_SUFFIXES = ("_path", "_dir", "_file")


def _resolve_paths(value, key=""):
    if isinstance(value, dict):
        return {item_key: _resolve_paths(item, item_key) for item_key, item in value.items()}
    if isinstance(value, list):
        return [_resolve_paths(item, key) for item in value]
    if (
        isinstance(value, str)
        and value
        and key.endswith(_PATH_SUFFIXES)
        and not os.path.isabs(value)
    ):
        return os.path.join(PROJECT_ROOT, value)
    return value


def load_system_config(path=SYSTEM_CONFIG_PATH):
    """读取参数文件并展开相对路径。"""
    if not os.path.exists(path):
        raise RuntimeError(f"system config not found: {path}")
    with open(path, "r", encoding="utf-8") as handle:
        return _resolve_paths(json.load(handle))


_SETTINGS = load_system_config()

ROBOT_CONFIG = _SETTINGS["robot"]
CAMERA_CONFIG = _SETTINGS["camera"]
GRIPPER_CONFIG = _SETTINGS["gripper"]
# 夹爪/灯光手动控制：UDP JSON 上报给客户控制器（不再使用 CAN）
CONTROL_UDP_CONFIG = _SETTINGS.get("control_udp", {"enabled": False})
SAMPLE_CAN_CONFIG = _SETTINGS["sample_can"]
CALIBRATION_CONFIG = _SETTINGS["calibration"]
OBJECT_CONFIG = _SETTINGS["object"]
GRASP_CONFIG = _SETTINGS["grasp"]
MODE_CONFIG = _SETTINGS["mode"]

# down/manual/joint/request 不带 joints 时，从 system.json 的 manual_joint 段读取
# 目标角（target_joints_deg / speed_percent / blend_radius_percent），每次请求
# 重新读文件，运行中修改即时生效。
MANUAL_JOINT_CONFIG = {
    "target_file": SYSTEM_CONFIG_PATH,
    "section": "manual_joint",
}

# 系统整体状态由哪些设备决定：required_devices 可填 robot_arm / camera / gripper，
# 列入的设备任一异常即判定整体 fault；未列入的设备只记录在 device_errors 中。
HEALTH_CONFIG = _SETTINGS["health"]

DETECTRON2_CONFIG = _SETTINGS["detectron2"]
TRAIN_CONFIG = _SETTINGS["train"]
DEBUG_CONFIG = _SETTINGS["debug"]
HOLE_KEYPOINT_CONFIG = _SETTINGS["hole_keypoint"]
HOLE_GRASP_CONFIG = _SETTINGS["hole_grasp"]
MQTT_CONFIG = _SETTINGS["mqtt"]
