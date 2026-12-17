from typing import Any, Dict, List, Optional, Tuple

from config.config import ROBOT_CONFIG

try:
    from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e
except ImportError as exc:  # pragma: no cover - depends on vendor SDK installation
    RoboticArm = None
    rm_thread_mode_e = None
    SDK_IMPORT_ERROR = exc
else:
    SDK_IMPORT_ERROR = None


class RealManRobot:
    """Adapter for the official RealMan Python SDK.

    The rest of the project uses poses as [x, y, z, rx, ry, rz], where position is
    meters and orientation is radians. This matches the SDK Cartesian APIs.
    """

    def __init__(self):
        self.host = ROBOT_CONFIG["host"]
        self.port = ROBOT_CONFIG["port"]
        self.timeout_ms = int(ROBOT_CONFIG.get("sdk_timeout_ms", ROBOT_CONFIG.get("timeout", 10) * 1000))
        self.default_speed = ROBOT_CONFIG["default_speed"]
        self.default_blend_radius = ROBOT_CONFIG["default_blend_radius"]
        self.default_block = int(ROBOT_CONFIG.get("default_block", 1))
        self.log_level = int(ROBOT_CONFIG.get("sdk_log_level", 3))
        self.run_mode = ROBOT_CONFIG.get("run_mode")
        self.joint_unit = ROBOT_CONFIG.get("joint_unit", "deg")
        self.arm = None
        self.handle = None
        self._connected = False

    def connect(self):
        if RoboticArm is None:
            print(f"RealMan Python SDK is not installed: {SDK_IMPORT_ERROR}")
            print("Install it with: pip install Robotic_Arm")
            return False

        try:
            self.arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
            try:
                self.handle = self.arm.rm_create_robot_arm(self.host, self.port, self.log_level)
            except TypeError:
                self.handle = self.arm.rm_create_robot_arm(self.host, self.port)
            if self.handle is None or getattr(self.handle, "id", -1) < 0:
                print("Failed to create RealMan robot arm handle")
                self.arm = None
                self.handle = None
                return False

            if hasattr(self.arm, "rm_set_timeout"):
                self.arm.rm_set_timeout(self.timeout_ms)
            if self.run_mode is not None and hasattr(self.arm, "rm_set_arm_run_mode"):
                ret = self.arm.rm_set_arm_run_mode(int(self.run_mode))
                if ret != 0:
                    print(f"Failed to set robot run mode, SDK return code: {ret}")
                    self.disconnect()
                    return False

            self._connected = True
            print(f"Connected to RealMan robot arm, handle id: {self.handle.id}")
            return True
        except Exception as e:
            print(f"Failed to connect to robot with RealMan SDK: {e}")
            self.disconnect()
            return False

    def disconnect(self):
        if self.arm is not None:
            try:
                ret = self.arm.rm_delete_robot_arm()
                if ret is not None and ret != 0:
                    print(f"Failed to delete RealMan robot arm handle, SDK return code: {ret}")
            except Exception as e:
                print(f"Failed to disconnect robot: {e}")
        self.arm = None
        self.handle = None
        self._connected = False

    def movej_p(self, pose, v=None, r=None, trajectory_connect=0, block=None):
        self._ensure_connected()
        pose = self._normalize_pose(pose)
        v, r, block = self._motion_args(v, r, block)
        ret = self.arm.rm_movej_p(pose, int(v), int(r), int(trajectory_connect), int(block))
        return self._sdk_ok(ret, "rm_movej_p")

    def movel(self, pose, v=None, r=None, trajectory_connect=0, block=None):
        self._ensure_connected()
        pose = self._normalize_pose(pose)
        v, r, block = self._motion_args(v, r, block)
        ret = self.arm.rm_movel(pose, int(v), int(r), int(trajectory_connect), int(block))
        return self._sdk_ok(ret, "rm_movel")

    def movej(self, joint, v=None, r=None, trajectory_connect=0, block=None):
        self._ensure_connected()
        joint = self._normalize_joint(joint)
        v, r, block = self._motion_args(v, r, block)
        ret = self.arm.rm_movej(joint, int(v), int(r), int(trajectory_connect), int(block))
        return self._sdk_ok(ret, "rm_movej")

    def movej_fd(self, joint, follow=False, expand=0, trajectory_mode=0, radio=0):
        """CANFD transparent joint transmission (rm_movej_canfd).

        ``follow=True`` (high follow) requires a send period of 10 ms or less;
        the 20 Hz jog loop runs at 50 ms, so it defaults to low follow.
        """
        self._ensure_connected()
        joint = self._normalize_joint(joint)
        # rm_movej_canfd builds a (c_float * 7) array: pad 6-DOF targets.
        joint = (list(joint) + [0.0] * 7)[:7]
        ret = self.arm.rm_movej_canfd(
            joint,
            bool(follow),
            float(expand),
            int(trajectory_mode),
            int(radio),
        )
        return self._sdk_ok(ret, "rm_movej_canfd")

    def get_current_pose(self):
        state = self._get_current_state()
        if state is None:
            return None
        return state.get("pose")

    def stop_motion(self):
        """Request the controller's arm stop, rather than changing speed defaults."""
        self._ensure_connected()
        return self._sdk_ok(self.arm.rm_set_arm_stop(), "rm_set_arm_stop")

    def get_current_joint(self):
        self._ensure_connected()

        try:
            ret = self.arm.rm_get_joint_degree()
        except AttributeError:
            state = self._get_current_state()
            return None if state is None else state.get("joint")

        code, value = self._split_sdk_result(ret)
        if code == 0:
            return value
        print(f"rm_get_joint_degree failed, SDK return code: {code}")
        return None

    def predict_joint_angles(self, pose):
        """Use a vendor IK helper when the installed SDK exposes one.

        SDK releases expose different names and optional arguments. Returning
        ``None`` keeps Cartesian motion compatible with releases without an IK
        helper while the runtime still checks joint readback before and after
        every segment.
        """
        self._ensure_connected()
        current = self.get_current_joint()
        for name in ("rm_algo_inverse_kinematics", "rm_algo_ik", "rm_get_inverse_kinematics"):
            method = getattr(self.arm, name, None)
            if method is None:
                continue
            attempts = ((pose, current), (pose, current, 0), (pose,),
                        (self.handle, pose, current), (self.handle, pose, current, 0),
                        (self.handle, pose))
            for arguments in attempts:
                try:
                    result = method(*arguments)
                except (TypeError, AttributeError):
                    continue
                if isinstance(result, tuple) and len(result) >= 2:
                    code, value = result[0], result[1]
                    if int(code) != 0:
                        continue
                    return value
                if isinstance(result, (list, tuple)) and len(result) in (6, 7):
                    return result
        return None

    def set_speed(self, speed):
        if not (1 <= int(speed) <= 100):
            print("Robot speed must be in range 1-100")
            return False
        self.default_speed = int(speed)
        return True

    def set_tool_do(self, io_num, state):
        """Tool-end digital output: state 1 = high (24 V), 0 = low."""
        self._ensure_connected()
        return self._sdk_ok(
            self.arm.rm_set_tool_do_state(int(io_num), int(state)),
            "rm_set_tool_do_state",
        )

    def set_do(self, io_num, state):
        """Controller digital output: state 1 = high, 0 = low."""
        self._ensure_connected()
        return self._sdk_ok(
            self.arm.rm_set_do_state(int(io_num), int(state)),
            "rm_set_do_state",
        )

    def set_voltage(self, voltage_type):
        """Tool-end power output level: 0=0V, 1=5V, 2=12V, 3=24V.

        The tool-end DO high level voltage follows this configuration.
        """
        self._ensure_connected()
        return self._sdk_ok(
            self.arm.rm_set_tool_voltage(int(voltage_type)),
            "rm_set_tool_voltage",
        )

    def get_voltage(self):
        self._ensure_connected()
        try:
            code, voltage = self.arm.rm_get_tool_voltage()
        except Exception as exc:
            print(f"rm_get_tool_voltage failed: {exc}")
            return None
        if code == 0:
            return voltage
        print(f"rm_get_tool_voltage failed, SDK return code: {code}")
        return None

    def _ensure_connected(self):
        if not self._connected or self.arm is None:
            raise RuntimeError("Robot not connected")

    def _motion_args(self, v, r, block):
        if v is None:
            v = self.default_speed
        if r is None:
            r = self.default_blend_radius
        if block is None:
            block = self.default_block
        return v, r, block

    def _normalize_pose(self, pose) -> List[float]:
        if len(pose) != 6:
            raise ValueError("Robot pose must be [x, y, z, rx, ry, rz]")
        return [float(value) for value in pose]

    def _normalize_joint(self, joint) -> List[float]:
        if len(joint) not in (6, 7):
            raise ValueError("Robot joint target must contain 6 or 7 joint values")
        values = [float(value) for value in joint]
        if self.joint_unit == "rad":
            values = [value * 180.0 / 3.141592653589793 for value in values]
        return values

    def _get_current_state(self) -> Optional[Dict[str, Any]]:
        self._ensure_connected()
        ret = self.arm.rm_get_current_arm_state()
        code, state = self._split_sdk_result(ret)
        if code == 0 and isinstance(state, dict):
            return state
        print(f"rm_get_current_arm_state failed, SDK return code: {code}")
        return None

    def _split_sdk_result(self, ret: Any) -> Tuple[int, Any]:
        if isinstance(ret, tuple) and len(ret) >= 2:
            return int(ret[0]), ret[1]
        if isinstance(ret, list) and len(ret) >= 2:
            return int(ret[0]), ret[1]
        return int(ret), None

    def _sdk_ok(self, ret: int, method_name: str) -> bool:
        if ret == 0:
            return True
        print(f"{method_name} failed, SDK return code: {ret}")
        return False

    def __del__(self):
        try:
            self.disconnect()
        except Exception:
            pass
