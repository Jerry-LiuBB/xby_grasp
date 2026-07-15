import cv2
import numpy as np
import pyrealsense2 as rs
from config.config import CAMERA_CONFIG


class RealSenseCamera:
    def __init__(self):
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.colorizer = rs.colorizer()
        self.align = rs.align(rs.stream.color)
        self.intrinsics = None
        self._initialized = False

    def init(self):
        self.config.enable_stream(rs.stream.depth, CAMERA_CONFIG["width"], CAMERA_CONFIG["height"], rs.format.z16, CAMERA_CONFIG["fps"])
        self.config.enable_stream(rs.stream.color, CAMERA_CONFIG["width"], CAMERA_CONFIG["height"], rs.format.bgr8, CAMERA_CONFIG["fps"])

        profile = self.pipeline.start(self.config)
        depth_sensor = profile.get_device().first_depth_sensor()
        depth_sensor.set_option(rs.option.min_distance, CAMERA_CONFIG["min_distance"])
        depth_sensor.set_option(rs.option.max_distance, CAMERA_CONFIG["max_distance"])
        
        preset_range = depth_sensor.get_option_range(rs.option.visual_preset)
        for i in range(int(preset_range.max)):
            preset_name = depth_sensor.get_option_value_description(rs.option.visual_preset, i)
            if CAMERA_CONFIG["preset"].lower() in preset_name.lower():
                depth_sensor.set_option(rs.option.visual_preset, i)
                break

        self.colorizer.set_option(rs.option.color_scheme, CAMERA_CONFIG["colorizer_scheme"])

        depth_profile = rs.video_stream_profile(profile.get_stream(rs.stream.depth))
        self.intrinsics = depth_profile.get_intrinsics()

        for _ in range(5):
            self.pipeline.wait_for_frames()

        self._initialized = True
        return True

    def get_frames(self):
        if not self._initialized:
            raise RuntimeError("Camera not initialized")

        frames = self.pipeline.wait_for_frames()
        aligned_frames = self.align.process(frames)

        depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not depth_frame or not color_frame:
            return None, None, None

        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())
        colorized_depth = np.asanyarray(self.colorizer.colorize(depth_frame).get_data())

        return color_image, depth_image, colorized_depth

    def get_depth_at_pixel(self, depth_image, x, y):
        if y < 0 or y >= depth_image.shape[0] or x < 0 or x >= depth_image.shape[1]:
            return 0.0

        depth_value = depth_image[y, x]
        if depth_value == 0:
            return 0.0

        return depth_value * 0.001

    def pixel_to_world(self, depth_image, x, y):
        depth = self.get_depth_at_pixel(depth_image, x, y)
        if depth == 0.0:
            return None

        result = rs.rs2_deproject_pixel_to_point(self.intrinsics, [x, y], depth)
        return np.array([result[0], result[1], result[2]])

    def get_intrinsics(self):
        return self.intrinsics

    def stop(self):
        if self._initialized:
            self.pipeline.stop()
            self._initialized = False

    def __del__(self):
        self.stop()