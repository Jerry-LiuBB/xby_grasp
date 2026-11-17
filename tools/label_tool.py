import cv2
import numpy as np
import os
import json
import sys
import time

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config.config import TRAIN_CONFIG, DETECTRON2_CONFIG
from dataset.custom_dataset import CustomDataset


def read_image_unicode(path, flags=cv2.IMREAD_COLOR):
    """Read images through Python so Windows Unicode paths work."""
    image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags)
    if image is None:
        raise IOError(f"Failed to read image: {path}")
    return image


def write_image_unicode(path, image):
    ok, encoded = cv2.imencode(os.path.splitext(path)[1], image)
    if not ok:
        raise IOError(f"Failed to encode image: {path}")
    temporary_path = path + ".tmp"
    with open(temporary_path, "wb") as image_file:
        image_file.write(encoded.tobytes())
    os.replace(temporary_path, path)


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
        self.drag_position = None
        self.status_text = "Ready"

    def load_images(self, image_dir=None, start_index=0):
        if image_dir is None:
            image_dir = self.dataset.image_dir

        image_extensions = [".jpg", ".jpeg", ".png", ".bmp"]
        self.image_list = []

        for filename in sorted(os.listdir(image_dir)):
            ext = os.path.splitext(filename)[1].lower()
            if ext in image_extensions:
                self.image_list.append(os.path.join(image_dir, filename))

        if self.image_list:
            self.current_index = max(0, min(start_index, len(self.image_list) - 1))
            self.load_image(self.image_list[self.current_index])
            print(f"Loaded {len(self.image_list)} images")
        else:
            print("No images found")

    def load_image(self, image_path):
        self.image = read_image_unicode(image_path)

        self.original_image = self.image.copy()
        self.mask = np.zeros(self.image.shape[:2], dtype=np.uint8)
        self.annotations = []
        self.current_bbox = []
        self.drag_position = None
        self.status_text = "Ready"

        image_name = os.path.basename(image_path)
        mask_path = self.dataset.get_mask_path(image_name)
        if os.path.exists(mask_path):
            self.mask = read_image_unicode(mask_path, cv2.IMREAD_GRAYSCALE)

        json_file = os.path.join(self.dataset.dataset_dir, "train.json")
        if os.path.exists(json_file):
            with open(json_file, "r", encoding="utf-8") as f:
                dataset_dicts = json.load(f)
            for record in dataset_dicts:
                if record["file_name"] == image_name:
                    self.annotations = record.get("annotations", [])
                    break

        self.update_display()

    def update_display(self):
        display = self.original_image.copy()

        if self.mask is not None:
            mask_color = np.zeros_like(display)
            mask_color[self.mask > 0] = self.brush_color
            display = cv2.addWeighted(display, 1, mask_color, 0.3, 0)

        for annotation in self.annotations:
            bbox = annotation["bbox"]
            x1, y1, x2, y2 = int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3])
            cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
            class_name = DETECTRON2_CONFIG["class_names"][annotation["category_id"]]
            cv2.putText(display, class_name, (x1, max(20, y1 - 7)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        if self.drawing and self.current_bbox and self.drag_position is not None:
            cv2.rectangle(display, self.current_bbox[0], self.drag_position, (0, 0, 255), 2)

        filename = os.path.basename(self.image_list[self.current_index]) if self.image_list else ""
        cv2.putText(display, f"{self.current_index + 1}/{len(self.image_list)} {filename} | N: Next P: Prev S: Save D: Delete Q: Quit",
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (255, 255, 255), 1)
        selected_class = DETECTRON2_CONFIG["class_names"][self.current_category_id]
        cv2.putText(display, f"Class: {selected_class} | Boxes: {len(self.annotations)} | {self.status_text}",
                    (8, display.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        cv2.imshow(self.window_name, display)

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drawing = True
            self.current_bbox = [(x, y)]
            self.drag_position = (x, y)
        elif event == cv2.EVENT_MOUSEMOVE:
            if self.drawing:
                self.drag_position = (x, y)
                self.update_display()
        elif event == cv2.EVENT_LBUTTONUP:
            if self.drawing:
                self.drawing = False
                self.current_bbox.append((x, y))
                if self.current_bbox[0] != self.current_bbox[1]:
                    height, width = self.image.shape[:2]
                    x1 = max(0, min(width, min(self.current_bbox[0][0], x)))
                    y1 = max(0, min(height, min(self.current_bbox[0][1], y)))
                    x2 = max(0, min(width, max(self.current_bbox[0][0], x)))
                    y2 = max(0, min(height, max(self.current_bbox[0][1], y)))

                    annotation = {
                        "bbox": [x1, y1, x2, y2],
                        "bbox_mode": 0,
                        "category_id": self.current_category_id,
                    }
                    if x2 > x1 and y2 > y1:
                        self.annotations.append(annotation)
                        self.status_text = "Modified - S to save"

                    mask_region = self.mask[y1:y2, x1:x2]
                    if np.any(mask_region > 0):
                        annotation["segmentation"] = self._mask_to_segmentation(x1, y1, x2, y2)

                self.current_bbox = []
                self.drag_position = None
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

            json_file = os.path.join(self.dataset.dataset_dir, "train.json")
            if os.path.exists(json_file):
                with open(json_file, "r", encoding="utf-8") as f:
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

            mask_path = self.dataset.get_mask_path(image_name)
            write_image_unicode(mask_path, self.mask)

            temporary_json = json_file + ".tmp"
            with open(temporary_json, "w", encoding="utf-8") as f:
                json.dump(dataset_dicts, f, indent=2, ensure_ascii=False)
            os.replace(temporary_json, json_file)

            self.status_text = "Saved"
            self.update_display()
            print(f"Saved annotation for {image_name}: {len(self.annotations)} boxes", flush=True)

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
            self.status_text = "Modified - S to save"
            self.update_display()
            print("Deleted last annotation")

    def clear_mask(self):
        self.mask = np.zeros(self.image.shape[:2], dtype=np.uint8)
        self.update_display()
        print("Mask cleared")

    def run(self, image_dir=None, start_index=0):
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

        self.load_images(image_dir, start_index)
        if not self.image_list:
            cv2.destroyAllWindows()
            return

        while True:
            key = cv2.waitKey(1) & 0xFF
            if ord('A') <= key <= ord('Z'):
                key += ord('a') - ord('A')

            if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
                self.save_annotation()
                break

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
                self.update_display()
            elif key == ord('s'):
                self.save_annotation()
            elif key in (ord('q'), 27):
                self.save_annotation()
                print("Quitting...")
                break

        cv2.destroyAllWindows()


def save_capture_pair(color_image, depth_image, color_path, depth_path):
    """Write a color/depth pair to Unicode paths without overwriting data."""
    encoded_images = []
    for image, path in ((color_image, color_path), (depth_image, depth_path)):
        extension = os.path.splitext(path)[1]
        ok, encoded = cv2.imencode(extension, image)
        if not ok:
            raise IOError(f"Failed to encode {path}")
        encoded_images.append((path, encoded.tobytes()))

    created_paths = []
    try:
        for path, data in encoded_images:
            # Python handles Windows Unicode paths; OpenCV imwrite may silently
            # return False for paths containing Chinese characters.
            with open(path, "xb") as image_file:
                created_paths.append(path)
                image_file.write(data)
    except Exception:
        for path in created_paths:
            os.remove(path)
        raise


def collect_images_from_camera(output_dir=None):
    camera = None
    try:
        from camera.realsense_camera import RealSenseCamera

        if output_dir is None:
            output_dir = os.path.join(TRAIN_CONFIG["dataset_dir"], "images")
        output_dir = os.path.abspath(output_dir)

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
        print(f"Color images: {output_dir}")
        print(f"Depth images: {depth_dir}")
        print("Press S or SPACE to save an image pair, Q or ESC to quit")

        existing_indices = []
        for directory in (output_dir, depth_dir):
            for name in os.listdir(directory):
                stem, extension = os.path.splitext(name)
                if stem.startswith("image_") and stem[6:].isdigit() and extension.lower() in (".jpg", ".png"):
                    existing_indices.append(int(stem[6:]))
        next_index = max(existing_indices, default=-1) + 1

        count = 0
        feedback = ""
        feedback_until = 0.0
        feedback_color = (0, 255, 0)
        while True:
            color_image, depth_image, _ = camera.get_frames()

            if color_image is not None:
                display = color_image.copy()
                cv2.putText(display, "S / SPACE: Save    Q / ESC: Quit", (12, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                cv2.putText(display, f"Saved this session: {count}", (12, 56),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                if time.monotonic() < feedback_until:
                    cv2.putText(display, feedback, (12, 84),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, feedback_color, 2)
                cv2.imshow("Camera", display)

            key = cv2.waitKey(1) & 0xFF

            if key in (ord('s'), ord('S'), ord(' ')) and color_image is not None and depth_image is not None:
                filename = f"image_{next_index:04d}.jpg"
                depth_filename = f"image_{next_index:04d}.png"
                try:
                    save_capture_pair(color_image, depth_image,
                                      os.path.join(output_dir, filename),
                                      os.path.join(depth_dir, depth_filename))
                except Exception as exc:
                    feedback = "Save failed - check capture log"
                    feedback_color = (0, 0, 255)
                    print(f"Save failed: {exc}", flush=True)
                else:
                    print(f"Saved {filename} and depth/{depth_filename}", flush=True)
                    count += 1
                    next_index += 1
                    feedback = f"Saved {filename} + depth PNG"
                    feedback_color = (0, 255, 0)
                feedback_until = time.monotonic() + 3.0
            elif key in (ord('q'), ord('Q'), 27):
                break

        print(f"Collected {count} images")

    except ImportError:
        print("RealSense camera module not available")
    except Exception as e:
        print(f"Error collecting images: {e}")
    finally:
        if camera is not None:
            camera.stop()
        cv2.destroyAllWindows()


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Label Tool for custom dataset")
    parser.add_argument("--mode", choices=["label", "collect"], default="label", help="Mode")
    parser.add_argument("--image-dir", type=str, default=None, help="Directory with images to label")
    parser.add_argument("--start-index", type=int, default=0, help="Image index to start labeling (zero-based)")

    args = parser.parse_args()

    if args.mode == "label":
        tool = LabelTool()
        tool.run(image_dir=args.image_dir, start_index=args.start_index)
    elif args.mode == "collect":
        collect_images_from_camera(args.image_dir)


if __name__ == "__main__":
    main()
