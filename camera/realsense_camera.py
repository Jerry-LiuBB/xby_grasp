import time

import cv2
import numpy as np
import pyrealsense2 as rs
from config.config import CAMERA_CONFIG


class RealSenseCamera:
    def __init__(self, color_size=None):
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.colorizer = rs.colorizer()
        self.align = rs.align(rs.stream.color)
        self.intrinsics = None
        self.color_intrinsics = None
        self.depth_scale = 0.001
        self.visual_preset = None
        self.spatial_filter = None
        self.temporal_filter = None
        self.hole_filling_filter = None
        self._initialized = False
        self._started = False
        self.color_size = color_size or (CAMERA_CONFIG["width"], CAMERA_CONFIG["height"])

    def _build_pipeline_config(self):
        config = rs.config()
        config.enable_stream(
            rs.stream.depth,
            CAMERA_CONFIG["width"],
            CAMERA_CONFIG["height"],
            rs.format.z16,
            CAMERA_CONFIG.get("depth_fps", CAMERA_CONFIG["fps"]),
        )
        config.enable_stream(
            rs.stream.color,
            self.color_size[0],
            self.color_size[1],
            rs.format.bgr8,
            CAMERA_CONFIG.get("color_fps", CAMERA_CONFIG["fps"]),
        )
        return config

    def init(self):
        if getattr(self, "_initialized", False) or getattr(self, "_started", False):
            self.stop()
        last_error = None
        for attempt in range(1, 5):
            try:
                self.config = self._build_pipeline_config()
                profile = self.pipeline.start(self.config)
                self._started = True
                depth_sensor = profile.get_device().first_depth_sensor()
                self.depth_scale = float(depth_sensor.get_depth_scale())
                print(f"RealSense depth scale: {self.depth_scale} m/unit")
                self._configure_visual_preset(depth_sensor)
                self._set_sensor_option(depth_sensor, rs.option.min_distance, CAMERA_CONFIG["min_distance"])
                self._set_sensor_option(depth_sensor, rs.option.max_distance, CAMERA_CONFIG["max_distance"])
                self._configure_depth_filters()

                self.colorizer.set_option(rs.option.color_scheme, CAMERA_CONFIG["colorizer_scheme"])

                color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
                self.color_intrinsics = color_profile.get_intrinsics()
                # get_frames() aligns depth into the color image; deprojection must use
                # the corresponding color intrinsics, not the original depth sensor.
                self.intrinsics = self.color_intrinsics

                for _ in range(5):
                    self.pipeline.wait_for_frames()

                self._initialized = True
                if attempt > 1:
                    print(f"RealSense camera started after {attempt} attempt(s)")
                return True
            except Exception as exc:
                last_error = exc
                try:
                    self.stop()
                except Exception:
                    pass
                if attempt < 4:
                    print(f"RealSense camera start attempt {attempt} failed: {exc}; retrying...")
                    try:
                        self.pipeline = rs.pipeline()
                    except Exception:
                        pass
                    time.sleep(0.5)
        raise RuntimeError(
            f"RealSense camera start failed after 4 attempts: {last_error}; "
            "check USB3 connection / camera not occupied by another process"
        )

    @staticmethod
    def _normalize_preset_name(value):
        """Normalize names such as ``HighAccuracy`` and ``High Accuracy``."""
        return "".join(character.lower() for character in str(value) if character.isalnum())

    def _configure_visual_preset(self, depth_sensor):
        requested = self._normalize_preset_name(CAMERA_CONFIG.get("preset", "High Accuracy"))
        try:
            option_range = depth_sensor.get_option_range(rs.option.visual_preset)
            step = float(option_range.step) or 1.0
            count = int(round((float(option_range.max) - float(option_range.min)) / step))
            values = [float(option_range.min) + index * step for index in range(count + 1)]
        except Exception as exc:
            print(f"Unable to enumerate RealSense visual presets: {exc}")
            return

        for value in values:
            try:
                preset_name = depth_sensor.get_option_value_description(rs.option.visual_preset, value)
            except Exception:
                continue
            normalized_name = self._normalize_preset_name(preset_name)
            if requested == normalized_name or requested in normalized_name or normalized_name in requested:
                try:
                    depth_sensor.set_option(rs.option.visual_preset, value)
                    self.visual_preset = preset_name
                    print(f"RealSense visual preset: {preset_name}")
                except Exception as exc:
                    print(f"Failed to set RealSense visual preset {preset_name}: {exc}")
                return

        print(f"RealSense visual preset not found: {CAMERA_CONFIG.get('preset')}")

    @staticmethod
    def _set_sensor_option(sensor, option, value):
        try:
            sensor.set_option(option, float(value))
        except Exception as exc:
            # Some firmware versions expose different sensor options.  Keep
            # initialization usable while making the omission visible.
            print(f"RealSense option {option} unavailable: {exc}")

    def _configure_depth_filters(self):
        if CAMERA_CONFIG.get("enable_spatial_filter", False):
            self.spatial_filter = rs.spatial_filter()
            self._set_sensor_option(
                self.spatial_filter,
                rs.option.filter_magnitude,
                CAMERA_CONFIG.get("spatial_filter_magnitude", 2),
            )
            self._set_sensor_option(
                self.spatial_filter,
                rs.option.filter_smooth_alpha,
                CAMERA_CONFIG.get("spatial_filter_alpha", 0.5),
            )
            self._set_sensor_option(
                self.spatial_filter,
                rs.option.filter_smooth_delta,
                CAMERA_CONFIG.get("spatial_filter_delta", 20),
            )
        if CAMERA_CONFIG.get("enable_temporal_filter", False):
            self.temporal_filter = rs.temporal_filter()
            self._set_sensor_option(
                self.temporal_filter,
                rs.option.filter_smooth_alpha,
                CAMERA_CONFIG.get("temporal_filter_alpha", 0.4),
            )
            self._set_sensor_option(
                self.temporal_filter,
                rs.option.filter_smooth_delta,
                CAMERA_CONFIG.get("temporal_filter_delta", 20),
            )
        if CAMERA_CONFIG.get("enable_hole_filling", False):
            self.hole_filling_filter = rs.hole_filling_filter()

    def get_frames(self, include_colorized_depth=True):
        if not self._initialized:
            raise RuntimeError("Camera not initialized")

        frames = self.pipeline.wait_for_frames(5000)
        aligned_frames = self.align.process(frames)

        depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not depth_frame or not color_frame:
            return None, None, None

        if self.spatial_filter is not None:
            depth_frame = self.spatial_filter.process(depth_frame)
        if self.temporal_filter is not None:
            depth_frame = self.temporal_filter.process(depth_frame)
        if self.hole_filling_filter is not None:
            depth_frame = self.hole_filling_filter.process(depth_frame)

        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())
        colorized_depth = None
        if include_colorized_depth:
            colorized_depth = np.asanyarray(self.colorizer.colorize(depth_frame).get_data())

        return color_image, depth_image, colorized_depth

    def get_depth_at_pixel(self, depth_image, x, y):
        if y < 0 or y >= depth_image.shape[0] or x < 0 or x >= depth_image.shape[1]:
            return 0.0

        depth_value = depth_image[y, x]
        if depth_value == 0:
            return 0.0

        return float(depth_value) * self.depth_scale

    def pixel_to_world(self, depth_image, x, y):
        depth = self.get_depth_at_pixel(depth_image, x, y)
        if depth == 0.0:
            return None

        result = rs.rs2_deproject_pixel_to_point(self.intrinsics, [x, y], depth)
        return np.array([result[0], result[1], result[2]])

    def get_intrinsics(self):
        return self.intrinsics

    def get_color_calibration(self):
        if self.color_intrinsics is None:
            raise RuntimeError("Camera not initialized")
        intrinsics = self.color_intrinsics
        if intrinsics.model not in (rs.distortion.none, rs.distortion.brown_conrady,
                                     rs.distortion.modified_brown_conrady, rs.distortion.inverse_brown_conrady):
            raise ValueError(f"Unsupported color distortion for OpenCV PnP: {intrinsics.model}")
        return {
            "width": intrinsics.width, "height": intrinsics.height,
            "camera_matrix": [[intrinsics.fx, 0, intrinsics.ppx], [0, intrinsics.fy, intrinsics.ppy], [0, 0, 1]],
            "distortion_coefficients": list(intrinsics.coeffs),
            "distortion_model": str(intrinsics.model),
        }

    def get_depth_scale(self):
        return self.depth_scale

    def stop(self):
        was_started = bool(getattr(self, "_started", False) or getattr(self, "_initialized", False))
        self._initialized = False
        self._started = False
        if was_started:
            try:
                self.pipeline.stop()
            except Exception as exc:
                print(f"RealSense stop warning: {exc}")

    def __del__(self):
        try:
            self.stop()
        except Exception:
            pass
