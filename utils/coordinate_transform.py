import numpy as np
from config.config import CALIBRATION_CONFIG


class CoordinateTransform:
    def __init__(self):
        self.camera_to_robot = np.array(CALIBRATION_CONFIG["camera_to_robot_transform"])
        self.intrinsic_matrix = np.array(CALIBRATION_CONFIG["intrinsic_matrix"])
        self.distortion_coefficients = np.array(CALIBRATION_CONFIG["distortion_coefficients"])

    def camera_to_robot_coordinates(self, camera_point):
        if camera_point is None:
            return None

        point_homogeneous = np.array([camera_point[0], camera_point[1], camera_point[2], 1.0])
        robot_point_homogeneous = self.camera_to_robot @ point_homogeneous

        return robot_point_homogeneous[:3]

    def pixel_to_camera(self, x, y, depth):
        fx = self.intrinsic_matrix[0, 0]
        fy = self.intrinsic_matrix[1, 1]
        cx = self.intrinsic_matrix[0, 2]
        cy = self.intrinsic_matrix[1, 2]

        if depth <= 0:
            return None

        camera_x = (x - cx) * depth / fx
        camera_y = (y - cy) * depth / fy
        camera_z = depth

        return np.array([camera_x, camera_y, camera_z])

    def pixel_to_robot(self, x, y, depth):
        camera_point = self.pixel_to_camera(x, y, depth)
        if camera_point is None:
            return None

        return self.camera_to_robot_coordinates(camera_point)

    def transform_pose(self, pose, transform_matrix):
        pose_homogeneous = np.array([pose[0], pose[1], pose[2], 1.0])
        transformed_position = transform_matrix @ pose_homogeneous

        new_pose = list(transformed_position[:3]) + pose[3:]
        return new_pose

    def apply_offset(self, pose, offset_x=0, offset_y=0, offset_z=0):
        new_pose = [
            pose[0] + offset_x,
            pose[1] + offset_y,
            pose[2] + offset_z,
            pose[3],
            pose[4],
            pose[5],
        ]
        return new_pose

    def euler_to_quaternion(self, rx, ry, rz):
        cx = np.cos(rx / 2)
        sx = np.sin(rx / 2)
        cy = np.cos(ry / 2)
        sy = np.sin(ry / 2)
        cz = np.cos(rz / 2)
        sz = np.sin(rz / 2)

        w = cx * cy * cz + sx * sy * sz
        x = sx * cy * cz - cx * sy * sz
        y = cx * sy * cz + sx * cy * sz
        z = cx * cy * sz - sx * sy * cz

        return [w, x, y, z]

    def quaternion_to_euler(self, w, x, y, z):
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = np.arctan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (w * y - z * x)
        if np.abs(sinp) >= 1:
            pitch = np.sign(sinp) * np.pi / 2
        else:
            pitch = np.arcsin(sinp)

        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)

        return [roll, pitch, yaw]

    def create_transform_matrix(self, translation, rotation_euler):
        rx, ry, rz = rotation_euler

        cx, sx = np.cos(rx), np.sin(rx)
        cy, sy = np.cos(ry), np.sin(ry)
        cz, sz = np.cos(rz), np.sin(rz)

        rotation_matrix = np.array([
            [cy * cz, -cy * sz, sy],
            [cx * sz + sx * sy * cz, cx * cz - sx * sy * sz, -sx * cy],
            [sx * sz - cx * sy * cz, sx * cz + cx * sy * sz, cx * cy],
        ])

        transform_matrix = np.eye(4)
        transform_matrix[:3, :3] = rotation_matrix
        transform_matrix[:3, 3] = translation

        return transform_matrix