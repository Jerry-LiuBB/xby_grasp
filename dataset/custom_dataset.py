import os
import json
import cv2
import numpy as np
from config.config import TRAIN_CONFIG, DETECTRON2_CONFIG


class CustomDataset:
    def __init__(self):
        self.dataset_dir = TRAIN_CONFIG["dataset_dir"]
        self.image_dir = os.path.join(self.dataset_dir, "images")
        self.mask_dir = os.path.join(self.dataset_dir, "masks")
        self.class_names = DETECTRON2_CONFIG["class_names"]
        self._init_dirs()

    def _init_dirs(self):
        os.makedirs(self.dataset_dir, exist_ok=True)
        os.makedirs(self.image_dir, exist_ok=True)
        os.makedirs(self.mask_dir, exist_ok=True)

    def add_image(self, image, image_name, annotations=None):
        image_path = os.path.join(self.image_dir, image_name)
        cv2.imwrite(image_path, image)

        if annotations is None:
            annotations = []

        return image_path

    def add_mask(self, mask, mask_name):
        mask_path = os.path.join(self.mask_dir, mask_name)
        cv2.imwrite(mask_path, mask)
        return mask_path

    def create_annotation(self, bbox, segmentation=None, category_id=0):
        annotation = {
            "bbox": bbox,
            "bbox_mode": 0,
            "category_id": category_id,
        }

        if segmentation is not None:
            annotation["segmentation"] = segmentation

        return annotation

    def save_dataset_json(self, dataset_dicts, split="train"):
        json_file = os.path.join(self.dataset_dir, f"{split}.json")

        with open(json_file, "w") as f:
            json.dump(dataset_dicts, f, indent=2)

        print(f"Dataset saved to {json_file}")
        return json_file

    def load_dataset_json(self, split="train"):
        json_file = os.path.join(self.dataset_dir, f"{split}.json")

        if not os.path.exists(json_file):
            return None

        with open(json_file, "r") as f:
            dataset_dicts = json.load(f)

        return dataset_dicts

    def get_image_paths(self):
        image_extensions = [".jpg", ".jpeg", ".png", ".bmp"]
        image_paths = []

        for filename in os.listdir(self.image_dir):
            ext = os.path.splitext(filename)[1].lower()
            if ext in image_extensions:
                image_paths.append(os.path.join(self.image_dir, filename))

        return image_paths

    def get_mask_path(self, image_name):
        name, ext = os.path.splitext(image_name)
        mask_name = f"{name}_mask.png"
        return os.path.join(self.mask_dir, mask_name)

    def generate_coco_format(self, images_with_annotations, split="train"):
        dataset_dicts = []

        for idx, (image_path, annotations) in enumerate(images_with_annotations):
            image_name = os.path.basename(image_path)
            img = cv2.imread(image_path)
            height, width = img.shape[:2]

            record = {
                "file_name": image_name,
                "image_id": idx,
                "height": height,
                "width": width,
                "annotations": annotations,
            }

            dataset_dicts.append(record)

        return self.save_dataset_json(dataset_dicts, split)

    def check_dataset_integrity(self):
        train_json = os.path.join(self.dataset_dir, "train.json")
        val_json = os.path.join(self.dataset_dir, "val.json")

        issues = []

        if not os.path.exists(train_json):
            issues.append(f"train.json not found at {train_json}")
        else:
            with open(train_json, "r") as f:
                train_data = json.load(f)
            for record in train_data:
                img_path = os.path.join(self.image_dir, record["file_name"])
                if not os.path.exists(img_path):
                    issues.append(f"Image not found: {record['file_name']}")

        if not os.path.exists(val_json):
            issues.append(f"val.json not found at {val_json}")

        if issues:
            print("Dataset integrity issues:")
            for issue in issues:
                print(f"  - {issue}")
            return False

        print("Dataset integrity check passed!")
        return True

    def split_dataset(self, train_ratio=0.8):
        image_paths = self.get_image_paths()
        np.random.seed(42)
        np.random.shuffle(image_paths)

        split_idx = int(len(image_paths) * train_ratio)
        train_images = image_paths[:split_idx]
        val_images = image_paths[split_idx:]

        print(f"Total images: {len(image_paths)}")
        print(f"Training images: {len(train_images)}")
        print(f"Validation images: {len(val_images)}")

        return train_images, val_images