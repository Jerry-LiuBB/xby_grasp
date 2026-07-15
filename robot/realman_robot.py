import json
import socket
import time
from config.config import ROBOT_CONFIG


class RealManRobot:
    def __init__(self):
        self.host = ROBOT_CONFIG["host"]
        self.port = ROBOT_CONFIG["port"]
        self.timeout = ROBOT_CONFIG["timeout"]
        self.socket = None
        self._connected = False

    def connect(self):
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.settimeout(self.timeout)
            self.socket.connect((self.host, self.port))
            self._connected = True
            return True
        except Exception as e:
            print(f"Failed to connect to robot: {e}")
            return False

    def disconnect(self):
        if self.socket:
            self.socket.close()
            self.socket = None
        self._connected = False

    def _send_command(self, command):
        if not self._connected:
            raise RuntimeError("Robot not connected")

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
            print(f"Failed to send command: {e}")
            return None

    def movej_p(self, pose, v=None, r=None, trajectory_connect=0):
        if v is None:
            v = ROBOT_CONFIG["default_speed"]
        if r is None:
            r = ROBOT_CONFIG["default_blend_radius"]

        pose_int = [int(p * 1000) if i < 3 else int(p * 1000) for i, p in enumerate(pose)]

        command = {
            "command": "movej_p",
            "pose": pose_int,
            "v": v,
            "r": r,
            "trajectory_connect": trajectory_connect,
        }

        response = self._send_command(command)
        if response and response.get("receive_state"):
            return self._wait_for_trajectory()
        return False

    def movel(self, pose, v=None, r=None, trajectory_connect=0):
        if v is None:
            v = ROBOT_CONFIG["default_speed"]
        if r is None:
            r = ROBOT_CONFIG["default_blend_radius"]

        pose_int = [int(p * 1000) if i < 3 else int(p * 1000) for i, p in enumerate(pose)]

        command = {
            "command": "movel",
            "pose": pose_int,
            "v": v,
            "r": r,
            "trajectory_connect": trajectory_connect,
        }

        response = self._send_command(command)
        if response and response.get("receive_state"):
            return self._wait_for_trajectory()
        return False

    def movej(self, joint, v=None, r=None, trajectory_connect=0):
        if v is None:
            v = ROBOT_CONFIG["default_speed"]
        if r is None:
            r = ROBOT_CONFIG["default_blend_radius"]

        joint_int = [int(j * 1000) for j in joint]

        command = {
            "command": "movej",
            "joint": joint_int,
            "v": v,
            "r": r,
            "trajectory_connect": trajectory_connect,
        }

        response = self._send_command(command)
        if response and response.get("receive_state"):
            return self._wait_for_trajectory()
        return False

    def _wait_for_trajectory(self, timeout=30):
        start_time = time.time()
        while time.time() - start_time < timeout:
            try:
                self.socket.settimeout(0.5)
                response = b""
                while True:
                    try:
                        chunk = self.socket.recv(1024)
                        if not chunk:
                            break
                        response += chunk
                        if b"\n" in response:
                            break
                    except socket.timeout:
                        break

                if response:
                    try:
                        data = json.loads(response.decode("utf-8").strip())
                        if data.get("state") == "current_trajectory_state":
                            return data.get("trajectory_state", False)
                    except json.JSONDecodeError:
                        pass
            except Exception as e:
                pass

            time.sleep(0.1)

        return False

    def get_current_pose(self):
        command = {"command": "get_pose"}
        response = self._send_command(command)
        if response and "pose" in response:
            pose = response["pose"]
            return [p / 1000.0 for p in pose]
        return None

    def get_current_joint(self):
        command = {"command": "get_joint"}
        response = self._send_command(command)
        if response and "joint" in response:
            joint = response["joint"]
            return [j / 1000.0 for j in joint]
        return None

    def set_speed(self, speed):
        command = {"command": "set_speed", "speed": speed}
        response = self._send_command(command)
        return response and response.get("set_state", False)

    def __del__(self):
        self.disconnect()