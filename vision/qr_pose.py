"""Ordinary QR decoding and metric pose estimation without Detectron2."""
import math

import cv2
import numpy as np

try:
    import zxingcpp
except ImportError:  # optional; OpenCV remains the primary decoder
    zxingcpp = None

from utils.rigid_transform import pose_difference, transform_to_pose


class QRPoseDetector:
    def __init__(self, cans, options=None):
        self.cans = cans
        self.options = options or {}
        self.decoder = cv2.QRCodeDetector()

    @staticmethod
    def object_points(size_m):
        # Canonical QR top-left, top-right, bottom-right, bottom-left.
        # Marker X is right, Y is down, Z points into the flat label.
        h = float(size_m) / 2
        return np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], np.float64)

    @staticmethod
    def pose_image_points(points, matrix, distortion, distortion_model):
        """Return points/coefficient pair in a projection model OpenCV supports.

        Inverse Brown coefficients describe a different mapping from OpenCV's
        forward Brown model. Deproject raw corners with librealsense, then use
        ideal pixel coordinates with zero distortion for PnP and reprojection.
        The original image/depth coordinates remain unchanged.
        """
        model = str(distortion_model or "brown_conrady").rsplit(".", 1)[-1]
        if model == "none":
            return points, np.zeros(5)
        if model in ("brown_conrady", "modified_brown_conrady"):
            return points, distortion
        if model != "inverse_brown_conrady":
            raise ValueError(f"Unsupported color distortion for QR pose: {distortion_model}")
        if distortion.size != 5:
            raise ValueError("Inverse Brown distortion requires five coefficients")
        import pyrealsense2 as rs
        intrinsics = rs.intrinsics()
        intrinsics.fx, intrinsics.fy = float(matrix[0, 0]), float(matrix[1, 1])
        intrinsics.ppx, intrinsics.ppy = float(matrix[0, 2]), float(matrix[1, 2])
        intrinsics.model = rs.distortion.inverse_brown_conrady
        intrinsics.coeffs = distortion.reshape(-1).tolist()
        rays = np.asarray([rs.rs2_deproject_pixel_to_point(intrinsics, point.tolist(), 1.0)
                           for point in points], dtype=np.float64)
        if not np.isfinite(rays).all() or np.any(rays[:, 2] <= 0):
            raise ValueError("Invalid deprojected QR corners")
        ideal = rays[:, :2] / rays[:, 2:3]
        ideal = ideal * [intrinsics.fx, intrinsics.fy] + [intrinsics.ppx, intrinsics.ppy]
        return ideal, np.zeros(5)

    def estimate_pose(self, corners, size_m, camera_matrix, distortion, depth_image=None, depth_scale=0.001,
                      distortion_model=None, base_rotation=None):
        points = np.asarray(corners, np.float64).reshape(4, 2)
        matrix = np.asarray(camera_matrix, np.float64)
        distortion = np.asarray(distortion, np.float64)
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
            raise ValueError("Invalid color camera intrinsics")
        if not np.isfinite(points).all() or not np.isfinite(distortion).all():
            raise ValueError("Non-finite QR corners or distortion")
        size_m = float(size_m)
        if not math.isfinite(size_m) or size_m <= 0:
            raise ValueError("marker_size_m must be positive")
        if min(np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)) < self.options.get("min_edge_px", 45):
            return {"pose_valid": False, "reason": "qr_too_small"}
        raw_points = points.copy()
        points, distortion = self.pose_image_points(points, matrix, distortion, distortion_model)
        objects = self.object_points(size_m)
        solved = cv2.solvePnPGeneric(objects, points, matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
        candidates = list(zip(solved[1], solved[2])) if solved[0] else []
        # ITERATIVE also handles IPPE's exactly front-facing degeneracy.
        ok, rvec, tvec = cv2.solvePnP(objects, points, matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            candidates.append((rvec, tvec))
        valid = []
        for rvec, tvec in candidates:
            rotation = cv2.Rodrigues(rvec)[0]
            translation = np.asarray(tvec).reshape(3)
            camera_points = objects @ rotation.T + translation
            if not np.isfinite(camera_points).all() or np.min(camera_points[:, 2]) <= 0:
                continue
            # Marker Z points into the label.  The camera must be on the
            # negative-Z side; this rejects IPPE's mirrored solution.
            camera_in_marker = -rotation.T @ translation
            if camera_in_marker[2] >= 0:
                continue
            distance = float(translation[2])
            if not self.options.get("min_distance_m", 0.15) <= distance <= self.options.get("max_distance_m", 1.5):
                continue
            tilt = math.degrees(math.acos(float(np.clip(rotation[2, 2], -1, 1))))
            if tilt > self.options.get("max_tilt_deg", 60):
                continue
            projected = cv2.projectPoints(objects, rvec, tvec, matrix, distortion)[0].reshape(4, 2)
            error = float(np.sqrt(np.mean(np.sum((projected - points)**2, axis=1))))
            if error > self.options.get("max_reprojection_error_px", 2.0):
                continue
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = rotation, translation
            if any(pose_difference(pose, old["T_camera_marker"])[1] < 0.01 for old in valid):
                continue
            valid.append({"pose_valid": True, "T_camera_marker": pose.tolist(),
                          "reprojection_error_px": error, "tilt_deg": tilt, "distance_m": distance})
        if not valid:
            return {"pose_valid": False, "reason": "qr_pose_quality_failed"}

        # A flat label on a vertical bracket has a horizontal normal (marker Z
        # points into the label).  When the camera-to-base rotation is known,
        # use that physical prior to resolve IPPE's two near-equal solutions.
        prefer_horizontal = bool(self.options.get("prefer_horizontal_normal")) and base_rotation is not None
        if prefer_horizontal:
            rotation_base = np.asarray(base_rotation, np.float64)
            for item in valid:
                rotation = np.asarray(item["T_camera_marker"])[:3, :3]
                normal_base = rotation_base @ rotation[:, 2]
                item["normal_horizontal_deg"] = math.degrees(
                    math.asin(min(1.0, abs(float(normal_base[2])))))
            valid.sort(key=lambda item: (item["normal_horizontal_deg"], item["reprojection_error_px"]))
            clear_winner = len(valid) < 2 or (
                valid[1]["normal_horizontal_deg"] - valid[0]["normal_horizontal_deg"]
                >= self.options.get("horizontal_normal_gap_deg", 5.0))
            if not clear_winner:
                # Both branches are equally horizontal; fall back to the
                # reprojection-based ambiguity rejection below.
                valid.sort(key=lambda item: item["reprojection_error_px"])
            best = valid[0]
        else:
            valid.sort(key=lambda item: item["reprojection_error_px"])
            best = valid[0]
            clear_winner = False

        if not clear_winner:
            for other in valid[1:]:
                angle = pose_difference(best["T_camera_marker"], other["T_camera_marker"])[1]
                gap = other["reprojection_error_px"] - best["reprojection_error_px"]
                if angle > self.options.get("ambiguity_rotation_deg", 12) and gap < self.options.get("ambiguity_error_gap_px", 0.15):
                    return {"pose_valid": False, "reason": "qr_pose_ambiguous"}
        pose = np.asarray(best["T_camera_marker"])
        best["translation_m"] = pose[:3, 3].tolist()
        best["rotation_rpy_deg"] = np.degrees(transform_to_pose(pose)[3:]).tolist()
        best["range_m"] = float(np.linalg.norm(pose[:3, 3]))
        best["depth_checked"] = False
        if depth_image is not None:
            if not math.isfinite(float(depth_scale)) or depth_scale <= 0:
                raise ValueError("depth_scale must be positive")
            center = np.mean(raw_points, axis=0).astype(int)
            u, v = center
            h, w = depth_image.shape[:2]
            if not (0 <= u < w and 0 <= v < h):
                return {"pose_valid": False, "reason": "qr_outside_depth_image"}
            patch = depth_image[max(0, v-3):min(h, v+4), max(0, u-3):min(w, u+4)]
            samples = patch[patch > 0].astype(float)
            if len(samples) < 5:
                return {"pose_valid": False, "reason": "qr_depth_invalid"}
            measured = float(np.median(samples)) * (depth_scale if depth_image.dtype.kind in "ui" else 1.0)
            best["depth_checked"] = True
            best["measured_depth_m"] = measured
            if abs(measured - best["distance_m"]) > self.options.get("max_depth_error_m", 0.025):
                return {"pose_valid": False, "reason": "qr_depth_mismatch", "measured_depth_m": measured,
                        "pnp_depth_m": best["distance_m"]}
        return best

    @staticmethod
    def _decode_zxing(image):
        """Decode small/blurry QR codes that OpenCV's decoder misses."""
        if zxingcpp is None:
            return []
        decoded = []
        for result in zxingcpp.read_barcodes(image):
            text = (result.text or "").strip()
            if not text or "QR" not in str(result.format).upper():
                continue
            position = result.position
            try:
                points = np.array([
                    [position.top_left.x, position.top_left.y],
                    [position.top_right.x, position.top_right.y],
                    [position.bottom_right.x, position.bottom_right.y],
                    [position.bottom_left.x, position.bottom_left.y],
                ], np.float64)
            except (AttributeError, TypeError):
                continue
            decoded.append((text, points))
        return decoded

    def detect(self, image, camera_matrix=None, distortion=None, depth_image=None, depth_scale=0.001,
               distortion_model=None, base_rotation=None):
        ok, payloads, corners, _ = self.decoder.detectAndDecodeMulti(image)
        decoded = []
        if ok and corners is not None:
            decoded = [(payload, points) for payload, points in zip(payloads, corners) if payload]
        if not decoded:
            # Some OpenCV versions detect small single symbols more reliably here.
            payload, points, _ = self.decoder.detectAndDecode(image)
            if payload and points is not None:
                decoded = [(payload, points)]
        if not decoded:
            decoded = self._decode_zxing(image)
        detections = []
        for payload, points in decoded:
            points = np.asarray(points).reshape(4, 2)
            can = self.cans.get(payload)
            detection = {"payload": payload, "known": can is not None, "corners": points.tolist(),
                         "pose_valid": False, "reason": "unknown_qr" if can is None else "camera_intrinsics_required"}
            if can:
                detection["can_type"] = can["can_type"]
                if camera_matrix is not None:
                    detection.update(self.estimate_pose(points, can["marker_size_m"], camera_matrix,
                                                        [] if distortion is None else distortion,
                                                        depth_image, depth_scale, distortion_model,
                                                        base_rotation))
                    if detection.get("pose_valid"):
                        detection.pop("reason", None)
            detections.append(detection)
        return detections

    @staticmethod
    def select(detections, payload=None):
        matches = [item for item in detections if item.get("known") and (payload is None or item["payload"] == payload)]
        if len(matches) != 1:
            raise ValueError("qr_target_not_found" if not matches else "qr_target_ambiguous")
        result = matches[0]
        if not result.get("pose_valid"):
            raise ValueError(result.get("reason", "qr_pose_invalid"))
        return result

    @staticmethod
    def draw(image, detections, camera_matrix=None):
        display = image.copy()
        for detection in detections:
            corners = np.rint(detection["corners"]).astype(np.int32)
            color = (0, 255, 0) if detection.get("pose_valid") else (0, 165, 255)
            cv2.polylines(display, [corners], True, color, 2)
            if camera_matrix is not None and detection.get("pose_valid") and detection.get("T_camera_marker") is not None:
                pose = np.asarray(detection["T_camera_marker"], dtype=np.float64)
                rvec = cv2.Rodrigues(pose[:3, :3])[0]
                tvec = pose[:3, 3].reshape(3, 1)
                # X red, Y green, Z blue (OpenCV convention); 6 cm axes.
                cv2.drawFrameAxes(display, np.asarray(camera_matrix, np.float64), None,
                                  rvec, tvec, 0.06, 2)
            lines = [f"{detection['payload']} {detection.get('reason', 'pose OK')}"]
            if detection.get("pose_valid"):
                x, y, z = detection["translation_m"]
                roll, pitch, yaw = detection["rotation_rpy_deg"]
                lines.extend([f"X={x:.3f} Y={y:.3f} Z={z:.3f} m  Range={detection['range_m']:.3f} m",
                              f"RPY={roll:.1f}, {pitch:.1f}, {yaw:.1f} deg"])
            height = display.shape[0]
            origin_x = max(5, min(int(corners[0, 0]), display.shape[1] - 460))
            origin_y = max(55, min(int(corners[0, 1]) - 8, height - 10 - 19 * (len(lines) - 1)))
            for index, line in enumerate(lines):
                cv2.putText(display, line, (origin_x, origin_y + index * 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        return display
