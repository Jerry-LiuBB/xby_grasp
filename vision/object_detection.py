import cv2
import numpy as np
import torch
import os
from config.config import OBJECT_CONFIG, DEBUG_CONFIG, DETECTRON2_CONFIG

try:
    from detectron2 import model_zoo
    from detectron2.engine import DefaultPredictor
    from detectron2.config import get_cfg
    from detectron2.data import MetadataCatalog, DatasetCatalog
    DETECTRON2_AVAILABLE = True
except ImportError:
    DETECTRON2_AVAILABLE = False
    print("Detectron2 not available, using fallback detection")


class ObjectDetector:
    def __init__(self):
        self.target_radius = OBJECT_CONFIG["target_radius"]
        self.target_height = OBJECT_CONFIG["target_height"]
        self.predictor = None
        self.metadata = None
        # RealSense normally reports millimeters (0.001 m/unit), but the
        # device scale is runtime-specific. RealSenseCamera updates this after
        # opening the device.
        self.depth_scale = 0.001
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
        cfg.merge_from_file(model_zoo.get_config_file(DETECTRON2_CONFIG["base_model"]))

        cfg.MODEL.ROI_HEADS.NUM_CLASSES = DETECTRON2_CONFIG["num_classes"]
        cfg.MODEL.ROI_HEADS.SCORE_THRESH_TEST = DETECTRON2_CONFIG["confidence_threshold"]
        cfg.MODEL.DEVICE = DETECTRON2_CONFIG["device"]

        if DETECTRON2_CONFIG["use_custom_model"]:
            custom_model_path = DETECTRON2_CONFIG["custom_model_path"]
            if os.path.exists(custom_model_path):
                cfg.MODEL.WEIGHTS = custom_model_path
            else:
                print(f"Custom model not found at {custom_model_path}, using pretrained model")
                cfg.MODEL.WEIGHTS = model_zoo.get_checkpoint_url(DETECTRON2_CONFIG["base_model"])
        else:
            cfg.MODEL.WEIGHTS = model_zoo.get_checkpoint_url(DETECTRON2_CONFIG["base_model"])

        self.predictor = DefaultPredictor(cfg)
        self.metadata = MetadataCatalog.get("custom_dataset")
        self.metadata.thing_classes = DETECTRON2_CONFIG["class_names"]
        self._initialized = True
        return True

    def detect_object(self, color_image, depth_image=None):
        if not self._initialized:
            self.init_detector()

        outputs = self.predictor(color_image)

        instances = outputs["instances"].to("cpu")
        pred_classes = instances.pred_classes.numpy()
        pred_boxes = instances.pred_boxes.tensor.numpy()
        scores = instances.scores.numpy()

        best_idx = None
        best_score = float("-inf")

        target_class_id = DETECTRON2_CONFIG["target_class_id"]
        for i, (cls, score) in enumerate(zip(pred_classes, scores)):
            if cls == target_class_id and score > best_score:
                best_score = score
                best_idx = i

        if best_idx is None:
            return {"detected": False}

        box = pred_boxes[best_idx]
        x1, y1, x2, y2 = box
        center_x = int((x1 + x2) / 2)
        center_y = int((y1 + y2) / 2)
        width = int(x2 - x1)
        height = int(y2 - y1)

        mask = None
        if hasattr(instances, "pred_masks") and instances.pred_masks is not None:
            mask = instances.pred_masks[best_idx].numpy()

        depth_value = 0.0
        if depth_image is not None:
            y_min = max(0, center_y - height // 2)
            y_max = min(depth_image.shape[0], center_y + height // 2)
            x_min = max(0, center_x - width // 2)
            x_max = min(depth_image.shape[1], center_x + width // 2)

            depth_region = depth_image[y_min:y_max, x_min:x_max]
            valid_depths = depth_region[depth_region > 0]
            if len(valid_depths) > 0:
                depth_value = np.mean(valid_depths) * self.depth_scale

        result = {
            "detected": True,
            "center": (center_x, center_y),
            "bbox": (int(x1), int(y1), int(x2), int(y2)),
            "width": width,
            "height": height,
            "depth": depth_value,
            "score": float(best_score),
            "mask": mask,
            "class_id": int(target_class_id),
            "class_name": DETECTRON2_CONFIG["class_names"][target_class_id],
        }

        if mask is not None:
            contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if len(contours) > 0:
                largest_contour = max(contours, key=cv2.contourArea)
                (cx, cy), radius = cv2.minEnclosingCircle(largest_contour)
                result["contour_center"] = (int(cx), int(cy))
                result["contour_radius"] = int(radius)

        return result

    def estimate_pose(self, detection_result, depth_image):
        if not detection_result["detected"]:
            return None

        if depth_image is None:
            return None

        center = detection_result.get("contour_center", detection_result["center"])
        x, y = center

        if y < 0 or y >= depth_image.shape[0] or x < 0 or x >= depth_image.shape[1]:
            return None

        mask = detection_result.get("mask")
        if mask is not None:
            valid_depth = depth_image[mask]
            valid_depth = valid_depth[valid_depth > 0]
            if len(valid_depth) > 0:
                depth_value = np.mean(valid_depth) * self.depth_scale
            else:
                depth_value = 0.0
        else:
            depth_value = detection_result["depth"]

        if depth_value <= 0:
            return None

        bbox = detection_result["bbox"]
        x1, y1, x2, y2 = bbox
        box_width = x2 - x1
        box_height = y2 - y1

        expected_width_pixels = (self.target_diameter / depth_value) * 300
        scale_factor = expected_width_pixels / max(box_width, 1)

        pitch_angle = np.arctan2(box_height - box_width, max(box_width, box_height))
        roll_angle = 0.0
        yaw_angle = 0.0

        return {
            "position": (x, y, depth_value),
            "orientation": {
                "roll": roll_angle,
                "pitch": pitch_angle,
                "yaw": yaw_angle,
            },
            "scale_factor": scale_factor,
            "confidence": detection_result["score"],
        }

    def draw_detection(self, image, detection_result):
        if not detection_result["detected"]:
            return image

        center = detection_result["center"]
        bbox = detection_result["bbox"]
        x1, y1, x2, y2 = bbox

        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(image, center, 5, (0, 0, 255), -1)

        depth = detection_result.get("depth", 0)
        score = detection_result.get("score", 0)
        class_name = detection_result.get("class_name", "object")
        cv2.putText(image, f"{class_name} Depth: {depth:.2f}m Score: {score:.2f}",
                    (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        if "contour_center" in detection_result:
            contour_center = detection_result["contour_center"]
            contour_radius = detection_result.get("contour_radius", 0)
            cv2.circle(image, contour_center, contour_radius, (255, 0, 0), 2)

        mask = detection_result.get("mask")
        if mask is not None:
            mask_color = np.zeros_like(image)
            mask_color[mask] = [0, 0, 255]
            image = cv2.addWeighted(image, 1, mask_color, 0.3, 0)

        return image

    def save_image(self, image, filename):
        if DEBUG_CONFIG["save_images"]:
            os.makedirs(DEBUG_CONFIG["image_save_path"], exist_ok=True)
            cv2.imwrite(os.path.join(DEBUG_CONFIG["image_save_path"], filename), image)

    @property
    def target_diameter(self):
        return OBJECT_CONFIG["target_diameter"]
