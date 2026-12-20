"""设备健康判定。

系统整体状态由 ``config/system.json`` 的 ``health.required_devices`` 决定：
列入清单的设备（robot_arm / camera / gripper）任一异常即视为整体故障，
未列入的设备只记录在 ``device_errors`` 中，不影响整体状态。
"""

from config.config import HEALTH_CONFIG

DEVICE_NAMES = ("robot_arm", "camera", "gripper")


def required_devices(config=None):
    """返回配置中有效的必需设备列表，忽略未知设备名。"""
    settings = HEALTH_CONFIG if config is None else config
    raw = settings.get("required_devices") or []
    return [name for name in raw if name in DEVICE_NAMES]


def evaluate_health(device_ok, config=None):
    """按必需设备清单评估整体健康度。

    device_ok: {"robot_arm": bool, "camera": bool, "gripper": bool}
    """
    required = required_devices(config)
    failed = [name for name in required if not device_ok.get(name, False)]
    return {
        "required_devices": required,
        "required_ok": not failed,
        "failed": failed,
    }
