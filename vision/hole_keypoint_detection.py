import os
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from config.config import CALIBRATION_CONFIG, HOLE_GRASP_CONFIG, HOLE_KEYPOINT_CONFIG
from utils.coordinate_transform import CoordinateTransform
from utils.hole_grasp_planner import HoleGraspPlanner

try:
    import cv2
    import torch
    from detectron2 import model_zoo
    from detectron2.config import get_cfg
    from detectron2.engine import DefaultPredictor
    from detectron2.data import MetadataCatalog
    DETECTRON2_AVAILABLE = True
except ImportError:
    DETECTRON2_AVAILABLE = False


class HoleKeypointDetector:
    """Detect the hole pair and produce grasp poses for the custom gripper."""

    def __init__(self):
        self.predictor = None
        self.metadata = None
        # Default matches the usual D435 depth scale; update from the active
        # camera with set_depth_scale() whenever a device is available.
        self.depth_scale = 0.001
        self.transform = CoordinateTransform()
        self.planner = HoleGraspPlanner(
            approach_distance_m=HOLE_GRASP_CONFIG["approach_distance_m"],
            insert_distance_m=HOLE_GRASP_CONFIG["insert_distance_m"],
            retreat_distance_m=HOLE_GRASP_CONFIG["retreat_distance_m"],
            min_hole_distance_m=HOLE_GRASP_CONFIG["min_hole_distance_m"],
            max_hole_distance_m=HOLE_GRASP_CONFIG["max_hole_distance_m"],
        )
        self._initialized = False

    def set_depth_scale(self, depth_scale):
        depth_scale = float(depth_scale)
        if depth_scale <= 0:
            raise ValueError("depth_scale must be positive")
        self.depth_scale = depth_scale

    def init_detector(self):
        if not DETECTRON2_AVAILABLE:
            raise ImportError("Detectron2 is not installed. Please install detectron2 first.")

        cfg = get_cfg()
        cfg.merge_from_file(model_zoo.get_config_file(HOLE_KEYPOINT_CONFIG["base_model"]))
        cfg.MODEL.ROI_HEADS.NUM_CLASSES = HOLE_KEYPOINT_CONFIG["num_classes"]
        cfg.MODEL.ROI_HEADS.SCORE_THRESH_TEST = HOLE_KEYPOINT_CONFIG["confidence_threshold"]
        cfg.MODEL.ROI_KEYPOINT_HEAD.NUM_KEYPOINTS = len(HOLE_KEYPOINT_CONFIG["keypoint_names"])
        cfg.MODEL.DEVICE = HOLE_KEYPOINT_CONFIG["device"]
        cfg.MODEL.WEIGHTS = HOLE_KEYPOINT_CONFIG["model_path"]

        self.predictor = DefaultPredictor(cfg)
        self.metadata = MetadataCatalog.get(HOLE_KEYPOINT_CONFIG["metadata_name"])
        self.metadata.thing_classes = HOLE_KEYPOINT_CONFIG["class_names"]
        self.metadata.keypoint_names = HOLE_KEYPOINT_CONFIG["keypoint_names"]
        self._initialized = True
        return True

    def detect(self, color_image, depth_image=None) -> Dict[str, Any]:
        if not self._initialized:
            self.init_detector()

        outputs = self.predictor(color_image)
        instances = outputs["instances"].to("cpu")
        if len(instances) == 0:
            return {"detected": False, "reason": "no_instance"}

        scores = instances.scores.numpy()
        best_idx = int(np.argmax(scores))
        score = float(scores[best_idx])
        keypoints = instances.pred_keypoints[best_idx].numpy()
        keypoint_map = self._keypoint_map(keypoints)

        result = {
            "detected": True,
            "confidence": score,
            "keypoints": keypoint_map,
            "bbox": instances.pred_boxes.tensor.numpy()[best_idx].astype(float).tolist(),
        }

        if depth_image is not None:
            result.update(self._plan_grasp_from_depth(keypoint_map, depth_image, score))
        return result

    def draw_detection(self, image, result: Dict[str, Any]):
        if not result.get("detected"):
            return image
        for name, point in result.get("keypoints", {}).items():
            if point["score"] < HOLE_KEYPOINT_CONFIG["keypoint_score_threshold"]:
                continue
            x, y = int(point["x"]), int(point["y"])
            cv2.circle(image, (x, y), 5, (0, 255, 255), -1)
            cv2.putText(image, name, (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        return image

    def _keypoint_map(self, keypoints: np.ndarray) -> Dict[str, Dict[str, float]]:
        names = HOLE_KEYPOINT_CONFIG["keypoint_names"]
        return {
            name: {"x": float(kp[0]), "y": float(kp[1]), "score": float(kp[2])}
            for name, kp in zip(names, keypoints)
        }

    def _plan_grasp_from_depth(
        self,
        keypoints: Dict[str, Dict[str, float]],
        depth_image,
        confidence: float,
    ) -> Dict[str, Any]:
        left_name = HOLE_KEYPOINT_CONFIG["left_hole_keypoint"]
        right_name = HOLE_KEYPOINT_CONFIG["right_hole_keypoint"]
        normal_refs = HOLE_KEYPOINT_CONFIG["normal_reference_keypoints"]

        left_2d = keypoints.get(left_name)
        right_2d = keypoints.get(right_name)
        if not self._valid_keypoint(left_2d) or not self._valid_keypoint(right_2d):
            return {"grasp_planned": False, "reason": "hole_keypoints_low_confidence"}

        left_3d = self._pixel_to_robot_with_depth(left_2d, depth_image)
        right_3d = self._pixel_to_robot_with_depth(right_2d, depth_image)
        if left_3d is None or right_3d is None:
            return {"grasp_planned": False, "reason": "hole_depth_invalid"}

        normal = self._estimate_normal(keypoints, depth_image, normal_refs)
        if normal is None:
            normal = np.array(HOLE_GRASP_CONFIG["default_approach_normal_robot"], dtype=float)

        plan = self.planner.plan_from_holes(left_3d, right_3d, normal, confidence)
        if plan is None:
            return {"grasp_planned": False, "reason": "pose_plan_failed"}

        return {
            "grasp_planned": True,
            "hole_pair": {
                "left_hole": left_3d.tolist(),
                "right_hole": right_3d.tolist(),
                "center": ((left_3d + right_3d) * 0.5).tolist(),
                "approach_normal": np.array(normal, dtype=float).tolist(),
            },
            "grasp_pose": plan.grasp_pose,
            "pre_grasp_pose": plan.pre_grasp_pose,
            "insert_pose": plan.insert_pose,
            "retreat_pose": plan.retreat_pose,
            "retry_offsets": self.planner.retry_offsets(),
            "diagnostics": plan.diagnostics,
        }

    def _valid_keypoint(self, point: Optional[Dict[str, float]]) -> bool:
        return bool(point and point["score"] >= HOLE_KEYPOINT_CONFIG["keypoint_score_threshold"])

    def _pixel_to_robot_with_depth(self, point: Dict[str, float], depth_image) -> Optional[np.ndarray]:
        depth = self._depth_at(depth_image, int(point["x"]), int(point["y"]))
        if depth is None:
            return None
        robot_point = self.transform.pixel_to_robot(point["x"], point["y"], depth)
        if robot_point is None:
            return None
        return np.array(robot_point, dtype=float)

    def _depth_at(self, depth_image, x: int, y: int, window: int = 5) -> Optional[float]:
        height, width = depth_image.shape[:2]
        x0, x1 = max(0, x - window), min(width, x + window + 1)
        y0, y1 = max(0, y - window), min(height, y + window + 1)
        region = depth_image[y0:y1, x0:x1]
        valid = region[region > 0]
        if len(valid) == 0:
            return None
        # Depth PNGs are commonly stored as uint16 millimeters. Live camera
        # frames use the device's native units and are converted with the
        # runtime depth scale. Keep the small compatibility heuristic for
        # standalone millimeter images.
        depth = float(np.median(valid))
        if depth > 10.0:
            depth *= self.depth_scale
        else:
            depth *= self.depth_scale if depth_image.dtype.kind in "ui" else 1.0
        return depth

    def _estimate_normal(
        self,
        keypoints: Dict[str, Dict[str, float]],
        depth_image,
        names: List[str],
    ) -> Optional[np.ndarray]:
        points = []
        for name in names:
            point = keypoints.get(name)
            if not self._valid_keypoint(point):
                continue
            robot_point = self._pixel_to_robot_with_depth(point, depth_image)
            if robot_point is not None:
                points.append(robot_point)
        if len(points) < 3:
            return None

        points = np.array(points, dtype=float)
        centroid = points.mean(axis=0)
        _, _, vh = np.linalg.svd(points - centroid)
        normal = vh[-1]
        default_normal = np.array(HOLE_GRASP_CONFIG["default_approach_normal_robot"], dtype=float)
        if np.dot(normal, default_normal) < 0:
            normal = -normal
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            return None
        return normal / norm

