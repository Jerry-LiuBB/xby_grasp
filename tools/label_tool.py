import cv2
import numpy as np
import os
import json
import sys

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config.config import TRAIN_CONFIG, DETECTRON2_CONFIG
from dataset.custom_dataset import CustomDataset


class LabelTool:
    def __init__(self):
        self.dataset = CustomDataset()
        self.image = None
        self.mask = None
        self.original_image = None
        self.annotations = []
        self.current_bbox = []
        self.drawing = False
        self.window_name = "Label Tool"
        self.image_list = []
        self.current_index = 0
        self.brush_size = 5
        self.brush_color = (0, 255, 0)
        self.current_category_id = 0

    def load_images(self, image_dir=None):
        if image_dir is None:
            image_dir = self.dataset.image_dir

        image_extensions = [".jpg", ".jpeg", ".png", ".bmp"]
        self.image_list = []

        for filename in sorted(os.listdir(image_dir)):
            ext = os.path.splitext(filename)[1].lower()
            if ext in image_extensions:
                self.image_list.append(os.path.join(image_dir, filename))

        if self.image_list:
            self.current_index = 0
            self.load_image(self.image_list[0])
            print(f"Loaded {len(self.image_list)} images")
        else:
            print("No images found")

    def load_image(self, image_path):
        self.image = cv2.imread(image_path)
        if self.image is None:
            print(f"Failed to load image: {image_path}")
            return

        self.original_image = self.image.copy()
        self.mask = np.zeros(self.image.shape[:2], dtype=np.uint8)
        self.annotations = []
        self.current_bbox = []

        image_name = os.path.basename(image_path)
        mask_path = self.dataset.get_mask_path(image_name)
        if os.path.exists(mask_path):
            self.mask = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE)

        json_file = os.path.join(TRAIN_CONFIG["dataset_dir"], "train.json")
        if os.path.exists(json_file):
            with open(json_file, "r") as f:
                dataset_dicts = json.load(f)
            for record in dataset_dicts:
                if record["file_name"] == image_name:
                    self.annotations = record.get("annotations", [])
                    break

        self.update_display()

    def update_display(self):
        display = self.image.copy()

        if self.mask is not None:
            mask_color = np.zeros_like(display)
            mask_color[self.mask > 0] = self.brush_color
            display = cv2.addWeighted(display, 1, mask_color, 0.3, 0)

        for annotation in self.annotations:
            bbox = annotation["bbox"]
            x1, y1, x2, y2 = int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3])
            cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)

        if len(self.current_bbox) == 2:
            cv2.rectangle(display, tuple(self.current_bbox[0]), tuple(self.current_bbox[1]), (0, 0, 255), 2)

        cv2.imshow(self.window_name, display)

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drawing = True
            self.current_bbox = [(x, y)]
        elif event == cv2.EVENT_MOUSEMOVE:
            if self.drawing:
                self.image = self.original_image.copy()
                if len(self.current_bbox) == 1:
                    cv2.rectangle(self.image, tuple(self.current_bbox[0]), (x, y), (0, 0, 255), 2)
                self.update_display()
        elif event == cv2.EVENT_LBUTTONUP:
            if self.drawing:
                self.drawing = False
                self.current_bbox.append((x, y))
                if self.current_bbox[0] != self.current_bbox[1]:
                    x1, y1 = min(self.current_bbox[0][0], self.current_bbox[1][0]), min(self.current_bbox[0][1], self.current_bbox[1][1])
                    x2, y2 = max(self.current_bbox[0][0], self.current_bbox[1][0]), max(self.current_bbox[0][1], self.current_bbox[1][1])

                    annotation = {
                        "bbox": [x1, y1, x2, y2],
                        "bbox_mode": 0,
                        "category_id": self.current_category_id,
                    }
                    self.annotations.append(annotation)

                    mask_region = self.mask[y1:y2, x1:x2]
                    if np.any(mask_region > 0):
                        annotation["segmentation"] = self._mask_to_segmentation(x1, y1, x2, y2)

                self.current_bbox = []
                self.update_display()
        elif event == cv2.EVENT_RBUTTONDOWN:
            self._draw_mask(x, y)

    def _draw_mask(self, x, y):
        if self.mask is None:
            return

        cv2.circle(self.mask, (x, y), self.brush_size, 255, -1)
        self.update_display()

    def _mask_to_segmentation(self, x1, y1, x2, y2):
        mask_region = self.mask[y1:y2, x1:x2]
        contours, _ = cv2.findContours(mask_region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        segmentation = []
        for contour in contours:
            contour = contour[:, 0, :]
            contour[:, 0] += x1
            contour[:, 1] += y1
            segmentation.append(contour.flatten().tolist())

        return segmentation

    def save_annotation(self):
        if self.image_list:
            image_path = self.image_list[self.current_index]
            image_name = os.path.basename(image_path)
            height, width = self.image.shape[:2]

            record = {
                "file_name": image_name,
                "image_id": self.current_index,
                "height": height,
                "width": width,
                "annotations": self.annotations,
            }

            json_file = os.path.join(TRAIN_CONFIG["dataset_dir"], "train.json")
            if os.path.exists(json_file):
                with open(json_file, "r") as f:
                    dataset_dicts = json.load(f)

                existing_idx = None
                for i, r in enumerate(dataset_dicts):
                    if r["file_name"] == image_name:
                        existing_idx = i
                        break

                if existing_idx is not None:
                    dataset_dicts[existing_idx] = record
                else:
                    dataset_dicts.append(record)
            else:
                dataset_dicts = [record]

            with open(json_file, "w") as f:
                json.dump(dataset_dicts, f, indent=2)

            mask_path = self.dataset.get_mask_path(image_name)
            cv2.imwrite(mask_path, self.mask)

            print(f"Saved annotation for {image_name}")

    def next_image(self):
        if self.current_index < len(self.image_list) - 1:
            self.save_annotation()
            self.current_index += 1
            self.load_image(self.image_list[self.current_index])
            print(f"Image {self.current_index + 1}/{len(self.image_list)}")
        else:
            print("Last image reached")

    def prev_image(self):
        if self.current_index > 0:
            self.save_annotation()
            self.current_index -= 1
            self.load_image(self.image_list[self.current_index])
            print(f"Image {self.current_index + 1}/{len(self.image_list)}")
        else:
            print("First image")

    def delete_annotation(self):
        if self.annotations:
            self.annotations.pop()
            self.update_display()
            print("Deleted last annotation")

    def clear_mask(self):
        self.mask = np.zeros(self.image.shape[:2], dtype=np.uint8)
        self.update_display()
        print("Mask cleared")

    def run(self):
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)

        print("\nLabel Tool Instructions:")
        print("Left click and drag: Draw bounding box")
        print("Right click: Draw mask")
        print("1/2: Select class (0=sample_can, 1=solid_sample)")
        print("n: Next image")
        print("p: Previous image")
        print("d: Delete last annotation")
        print("c: Clear mask")
        print("s: Save current annotation")
        print("q: Quit")
        print("\nLoading images...")

        self.load_images()

        while True:
            key = cv2.waitKey(1) & 0xFF

            if key == ord('n'):
                self.next_image()
            elif key == ord('p'):
                self.prev_image()
            elif key == ord('d'):
                self.delete_annotation()
            elif key == ord('c'):
                self.clear_mask()
            elif key in (ord('1'), ord('2')):
                self.current_category_id = key - ord('1')
                names = DETECTRON2_CONFIG["class_names"]
                if self.current_category_id < len(names):
                    print(f"Selected class: {names[self.current_category_id]}")
            elif key == ord('s'):
                self.save_annotation()
            elif key == ord('q'):
                self.save_annotation()
                print("Quitting...")
                break

        cv2.destroyAllWindows()


def collect_images_from_camera(output_dir=None):
    try:
        from camera.realsense_camera import RealSenseCamera

        if output_dir is None:
            output_dir = os.path.join(TRAIN_CONFIG["dataset_dir"], "images")

        os.makedirs(output_dir, exist_ok=True)
        depth_dir = os.path.join(os.path.dirname(output_dir), "depth")
        os.makedirs(depth_dir, exist_ok=True)

        camera = RealSenseCamera()
        camera.init()
        depth_scale = camera.get_depth_scale()
        scale_path = os.path.join(os.path.dirname(output_dir), "depth_scale.json")
        with open(scale_path, "w", encoding="utf-8") as scale_file:
            json.dump({"depth_scale_m_per_unit": depth_scale, "depth_unit": "device_native"}, scale_file, indent=2)
        print(f"Depth scale: {depth_scale} m/unit")

        print("Collecting images from camera...")
        print("Press 's' to save image, 'q' to quit")

        count = 0
        while True:
            color_image, depth_image, _ = camera.get_frames()

            if color_image is not None:
                cv2.imshow("Camera", color_image)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('s') and color_image is not None and depth_image is not None:
                filename = f"image_{count:04d}.jpg"
                cv2.imwrite(os.path.join(output_dir, filename), color_image)
                depth_filename = f"image_{count:04d}.png"
                cv2.imwrite(os.path.join(depth_dir, depth_filename), depth_image)
                print(f"Saved {filename} and depth/{depth_filename}")
                count += 1
            elif key == ord('q'):
                break

        camera.stop()
        cv2.destroyAllWindows()
        print(f"Collected {count} images")

    except ImportError:
        print("RealSense camera module not available")
    except Exception as e:
        print(f"Error collecting images: {e}")


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Label Tool for custom dataset")
    parser.add_argument("--mode", choices=["label", "collect"], default="label", help="Mode")
    parser.add_argument("--image-dir", type=str, default=None, help="Directory with images to label")

    args = parser.parse_args()

    if args.mode == "label":
        tool = LabelTool()
        if args.image_dir:
            tool.load_images(args.image_dir)
        tool.run()
    elif args.mode == "collect":
        collect_images_from_camera(args.image_dir)


if __name__ == "__main__":
    main()
