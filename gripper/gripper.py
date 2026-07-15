import json
import socket
import time
from config.config import GRIPPER_CONFIG, ROBOT_CONFIG


class Gripper:
    def __init__(self):
        self.host = ROBOT_CONFIG["host"]
        self.port = ROBOT_CONFIG["port"]
        self.timeout = ROBOT_CONFIG["timeout"]
        self.socket = None
        self._connected = False
        self.open_angle = GRIPPER_CONFIG["open_angle"]
        self.close_angle = GRIPPER_CONFIG["close_angle"]

    def connect(self):
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.settimeout(self.timeout)
            self.socket.connect((self.host, self.port))
            self._connected = True
            return True
        except Exception as e:
            print(f"Failed to connect to gripper: {e}")
            return False

    def disconnect(self):
        if self.socket:
            self.socket.close()
            self.socket = None
        self._connected = False

    def _send_command(self, command):
        if not self._connected:
            raise RuntimeError("Gripper not connected")

        try:
            json_str = json.dumps(command) + "\n"
            self.socket.sendall(json_str.encode("utf-8"))

            response = b""
            while True:
                chunk = self.socket.recv(1024)
                if not chunk:
                    break
                response += chunk
                if b"\n" in response:
                    break

            if response:
                return json.loads(response.decode("utf-8").strip())
            return None
        except Exception as e:
            print(f"Failed to send gripper command: {e}")
            return None

    def hand_follow_angle(self, angle):
        if isinstance(angle, int):
            hand_angle = [angle]
        elif isinstance(angle, list):
            hand_angle = angle
        else:
            raise ValueError("angle must be int or list")

        command = {
            "command": "hand_follow_angle",
            "hand_angle": hand_angle,
        }

        response = self._send_command(command)
        return response and response.get("set_state", False)

    def open(self):
        return self.hand_follow_angle(self.open_angle)

    def close(self):
        return self.hand_follow_angle(self.close_angle)

    def set_angle(self, angle):
        return self.hand_follow_angle(angle)

    def get_state(self):
        command = {"command": "get_rm_plus_state_info"}
        response = self._send_command(command)
        if response and "state_info" in response:
            return response["state_info"]
        return None

    def get_base_info(self):
        command = {"command": "get_rm_plus_base_info"}
        response = self._send_command(command)
        if response and "base_info" in response:
            return response["base_info"]
        return None

    def set_rm_plus_mode(self, mode=115200):
        command = {
            "command": "set_rm_plus_mode",
            "mode": mode,
        }

        response = self._send_command(command)
        return response and response.get("set_state", False)

    def __del__(self):
        self.disconnect()