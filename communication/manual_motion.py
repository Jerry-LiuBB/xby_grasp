"""Shared validation for operation mode switching and manual joint motion.

Both the mock runtime (frontend联调) and the hardware runtime (RealMan arm)
use these helpers so that MQTT callers get identical error codes regardless
of which runtime the service is running.
"""

import math


DEFAULT_MODE_CONFIG = {
    "default_mode": "auto",
    "allowed_modes": ["auto", "manual"],
    "manual_joint_unit": "deg",
    "manual_default_speed": 10,
    "manual_min_speed": 1,
    "manual_max_speed": 30,
    "manual_joint_count": 6,
}


def merge_mode_config(mode_config):
    merged = dict(DEFAULT_MODE_CONFIG)
    if mode_config:
        merged.update(mode_config)
    return merged


def validate_mode_switch(requested, current_mode, current_task_id, system_state, allowed_modes):
    """Return (normalized_mode, error_payload). Exactly one of the two is None."""
    mode = str(requested or "").strip().lower()
    if mode not in allowed_modes:
        return None, {
            "accepted": False,
            "code": "invalid_mode",
            "mode": current_mode,
            "message": f"mode must be one of: {', '.join(allowed_modes)}",
        }
    if current_task_id is not None:
        return None, {
            "accepted": False,
            "code": "task_active",
            "mode": current_mode,
            "message": "stop or finish the active task before switching mode",
        }
    if system_state == "manual_moving":
        return None, {
            "accepted": False,
            "code": "motion_active",
            "mode": current_mode,
            "message": "wait for the active manual motion before switching mode",
        }
    if system_state == "emergency_stop":
        return None, {
            "accepted": False,
            "code": "emergency_stop",
            "mode": current_mode,
            "message": "reset the system before switching mode",
        }
    return mode, None


def validate_manual_motion_allowed(operation_mode, system_state):
    """Return an error payload if manual motion must be rejected right now.

    Implements the safety constraint from the integration agreement: no motion
    is allowed while the system is in emergency stop.
    """
    if operation_mode != "manual":
        return {
            "accepted": False,
            "code": "mode_mismatch",
            "mode": operation_mode,
            "message": "manual joint commands require manual mode",
        }
    if system_state == "emergency_stop":
        return {
            "accepted": False,
            "code": "emergency_stop",
            "mode": operation_mode,
            "message": "reset the system before manual motion",
        }
    return None


def validate_manual_joint_command(joints, speed, joint_unit, blend_radius, mode_config):
    """Return (normalized_command, error_payload). Exactly one of the two is None."""
    joint_count = int(mode_config["manual_joint_count"])
    if not isinstance(joints, (list, tuple)) or len(joints) != joint_count:
        return None, {
            "accepted": False,
            "code": "invalid_joint_count",
            "message": f"joints must contain {joint_count} values",
        }

    default_speed = int(mode_config["manual_default_speed"])
    min_speed = int(mode_config["manual_min_speed"])
    max_speed = int(mode_config["manual_max_speed"])

    try:
        values = [float(value) for value in joints]
        speed_value = default_speed if speed is None else int(speed)
        blend_value = 0 if blend_radius is None else int(blend_radius)
    except (TypeError, ValueError):
        return None, {
            "accepted": False,
            "code": "invalid_joint_command",
            "message": "joints, speed and blend_radius must be numeric",
        }

    if not all(math.isfinite(value) for value in values):
        return None, {
            "accepted": False,
            "code": "invalid_joint_command",
            "message": "joint values must be finite",
        }

    if not min_speed <= speed_value <= max_speed:
        return None, {
            "accepted": False,
            "code": "invalid_speed",
            "message": f"speed must be between {min_speed} and {max_speed} percent",
        }

    unit = str(joint_unit or mode_config["manual_joint_unit"]).lower()
    if unit not in {"deg", "rad"}:
        return None, {
            "accepted": False,
            "code": "invalid_joint_unit",
            "message": "joint_unit must be 'deg' or 'rad'",
        }

    if not 0 <= blend_value <= 100:
        return None, {
            "accepted": False,
            "code": "invalid_blend_radius",
            "message": "blend_radius must be between 0 and 100 percent",
        }

    return {
        "joints": values,
        "joint_unit": unit,
        "speed_percent": speed_value,
        "blend_radius_percent": blend_value,
    }, None
