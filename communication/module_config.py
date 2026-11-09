"""Module business config store backing the MQTT config get/set interface.

Keys and value types are fixed by DEFAULT_MODULE_CONFIG; set_config only
accepts known keys with matching types so that frontend配置错误被明确拒绝.
"""


DEFAULT_MODULE_CONFIG = {
    "recognition.min_confidence": 0.7,
    "recognition.keypoint_min_confidence": 0.6,
    "recognition.search_enabled": True,
    "recognition.search_step_deg": 15.0,
    "recognition.search_max_steps": 3,
    "recognition.search_yaw_joint_index": 5,
    "grasp.approach_offset_m": 0.15,
    "grasp.lift_offset_m": 0.20,
    "grasp.move_speed_percent": 30,
    "grasp.grasp_speed_percent": 20,
    "task.default_timeout_ms": 60000,
    # The confirmed light controller is switch-only.  Keep the capability in
    # the config response so a frontend can discover it without guessing.
    "light.brightness_supported": False,
}


class ModuleConfig:
    def __init__(self, initial=None):
        self._values = dict(DEFAULT_MODULE_CONFIG)
        if initial:
            updated, rejected = self.apply(initial)
            # Initial values come from local config files; report but keep valid ones.
            self._values.update(updated)

    def get(self, key, default=None):
        return self._values.get(key, default)

    def all(self):
        return dict(self._values)

    def apply(self, updates):
        """Validate and apply updates. Returns (updated_keys, rejected_dict)."""
        if not isinstance(updates, dict):
            return [], {"config": "must be an object"}
        updated = []
        rejected = {}
        for key, value in updates.items():
            if key not in DEFAULT_MODULE_CONFIG:
                rejected[key] = "unknown config key"
                continue
            expected = DEFAULT_MODULE_CONFIG[key]
            try:
                if isinstance(expected, bool):
                    if not isinstance(value, bool):
                        raise TypeError
                elif isinstance(expected, int):
                    if isinstance(value, bool) or int(value) != value:
                        raise TypeError
                    value = int(value)
                elif isinstance(expected, float):
                    if isinstance(value, bool):
                        raise TypeError
                    value = float(value)
                else:
                    raise TypeError
            except (TypeError, ValueError):
                rejected[key] = "value type mismatch"
                continue
            self._values[key] = value
            updated.append(key)
        return updated, rejected


def validate_light_command(payload, max_brightness=100, supports_brightness=False):
    """Validate a light control payload. Returns (error, changes).

    The confirmed hardware supports on/off only.  A brightness field is
    rejected explicitly instead of being silently ignored, which prevents the
    frontend from believing a dimming command was applied.
    """
    if not isinstance(payload, dict):
        return {"accepted": False, "code": "invalid_light_command", "message": "payload must be an object"}, None
    unknown = set(payload) - {"on", "brightness"}
    if unknown:
        return {
            "accepted": False,
            "code": "invalid_light_command",
            "message": f"unsupported light fields: {', '.join(sorted(unknown))}",
        }, None
    changes = {}
    if "brightness" in payload:
        if not supports_brightness:
            return {
                "accepted": False,
                "code": "brightness_unsupported",
                "message": "the confirmed light controller supports on/off only",
            }, None
        try:
            brightness = int(payload["brightness"])
        except (TypeError, ValueError):
            return {
                "accepted": False,
                "code": "invalid_light_command",
                "message": "brightness must be an integer",
            }, None
        if not 0 <= brightness <= max_brightness:
            return {
                "accepted": False,
                "code": "invalid_light_command",
                "message": f"brightness must be between 0 and {max_brightness}",
            }, None
        changes["brightness"] = brightness
    if "on" in payload:
        if not isinstance(payload["on"], bool):
            return {
                "accepted": False,
                "code": "invalid_light_command",
                "message": "on must be a boolean",
            }, None
        changes["on"] = payload["on"]
    if not changes:
        return {
            "accepted": False,
            "code": "invalid_light_command",
            "message": "payload must contain the boolean field 'on'",
        }, None
    return None, changes
