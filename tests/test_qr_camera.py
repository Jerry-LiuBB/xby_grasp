"""Aligned images must use the color stream's actual intrinsics."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from camera.realsense_camera import RealSenseCamera, rs
from utils.qr_grasp import load_config
from utils.rigid_transform import pose_difference, pose_to_transform
from vision.qr_pose import QRPoseDetector


class QRCameraTests(unittest.TestCase):
    def test_color_calibration_preserves_inverse_model_and_coefficients(self):
        camera = RealSenseCamera.__new__(RealSenseCamera)
        camera._initialized = False
        camera.color_intrinsics = SimpleNamespace(width=1280, height=720, fx=910, fy=912,
                                                  ppx=640, ppy=360, model=rs.distortion.inverse_brown_conrady,
                                                  coeffs=[-.2, .04, .003, -.004, .01])
        calibration = camera.get_color_calibration()
        self.assertEqual(calibration["distortion_model"], "distortion.inverse_brown_conrady")
        self.assertEqual(calibration["distortion_coefficients"], camera.color_intrinsics.coeffs)
        camera.color_intrinsics.model = rs.distortion.kannala_brandt4
        with self.assertRaisesRegex(ValueError, "Unsupported color distortion"):
            camera.get_color_calibration()

    def test_inverse_brown_metric_pose_off_axis_and_raw_depth_coordinates(self):
        detector = QRPoseDetector(load_config()["cans"], {"min_edge_px": 10})
        matrix = np.array([[910., 0, 640], [0, 912., 360], [0, 0, 1]])
        coeffs = np.array([-.2, .04, .003, -.004, .01])
        intrinsics = rs.intrinsics()
        intrinsics.width, intrinsics.height = 1280, 720
        intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy = 910., 912., 640., 360.
        intrinsics.model, intrinsics.coeffs = rs.distortion.inverse_brown_conrady, coeffs.tolist()
        size = load_config()["cans"]["CAN_A"]["marker_size_m"]
        for position in ([.12, -.06, .35, .12, -.2, .3], [-.13, .07, .4, -.15, .25, -.2]):
            with self.subTest(position=position):
                expected = pose_to_transform(position)
                camera_points = detector.object_points(size) @ expected[:3, :3].T + expected[:3, 3]
                rays = camera_points[:, :2] / camera_points[:, 2:3]
                # Build distorted input corners by numerically inverting the
                # independent SDK deprojection, using nonzero coefficients.
                raw = rays * [910., 912.] + [640., 360.]
                for _ in range(50):
                    actual = np.asarray([rs.rs2_deproject_pixel_to_point(intrinsics, p.tolist(), 1.)[:2]
                                         for p in raw])
                    raw += (rays - actual) * [910., 912.]
                ideal = rays * [910., 912.] + [640., 360.]
                self.assertGreater(np.max(np.linalg.norm(raw - ideal, axis=1)), 3)
                # Nonzero depth exists only at the raw-image center, away from
                # the corrected coordinates used for PnP.
                depth = np.zeros((720, 1280), np.uint16)
                u, v = np.mean(raw, axis=0).astype(int)
                depth[v-3:v+4, u-3:u+4] = round(position[2] * 1000)
                result = detector.estimate_pose(raw, size, matrix, coeffs, depth, .001,
                                                distortion_model="distortion.inverse_brown_conrady")
                self.assertTrue(result["pose_valid"], result)
                distance, angle = pose_difference(result["T_camera_marker"], expected)
                self.assertLess(distance, 2e-5)
                self.assertLess(angle, .1)
                self.assertTrue(result["depth_checked"])
                np.testing.assert_allclose(result["translation_m"], position[:3], atol=2e-5)
                self.assertAlmostEqual(result["range_m"], np.linalg.norm(position[:3]), places=4)
                self.assertAlmostEqual(result["distance_m"], position[2], places=4)
                # Ensure detect() passes the model through to the geometry.
                detector.decoder = Mock()
                detector.decoder.detectAndDecodeMulti.return_value = (True, ["CAN_A"], [raw], None)
                detections = detector.detect(np.zeros((720, 1280, 3), np.uint8), matrix, coeffs,
                                             depth, .001, distortion_model=rs.distortion.inverse_brown_conrady)
                self.assertTrue(detections[0]["pose_valid"], detections)
                detector.draw(np.zeros((720, 1280, 3), np.uint8), detections)

    def test_init_uses_color_intrinsics_for_aligned_depth(self):
        intrinsics = SimpleNamespace(width=1280, height=720, fx=910, fy=912, ppx=640, ppy=360,
                                     model=rs.distortion.none, coeffs=[0]*5)
        profile = Mock()
        profile.get_stream.return_value.get_intrinsics.return_value = intrinsics
        profile.get_device.return_value.first_depth_sensor.return_value.get_depth_scale.return_value = 0.001
        camera = RealSenseCamera.__new__(RealSenseCamera)
        camera.pipeline, camera.config, camera.colorizer = Mock(), Mock(), Mock()
        camera.pipeline.start.return_value = profile
        camera.color_size, camera._initialized = (1280, 720), False
        with patch("camera.realsense_camera.rs.video_stream_profile", side_effect=lambda stream: stream), \
                patch.object(camera, "_configure_visual_preset"), \
                patch.object(camera, "_set_sensor_option"), \
                patch.object(camera, "_configure_depth_filters"):
            camera.init()
        self.assertIs(camera.get_intrinsics(), intrinsics)
        calibration = camera.get_color_calibration()
        self.assertEqual(calibration["width"], 1280)
        self.assertEqual(calibration["camera_matrix"][0][0], 910)
        self.assertEqual(calibration["camera_matrix"][1][1], 912)
        camera.stop()


if __name__ == "__main__":
    unittest.main()
