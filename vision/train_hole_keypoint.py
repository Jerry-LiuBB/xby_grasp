import argparse
import json
import os
import sys

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from detectron2 import model_zoo
from detectron2.checkpoint import DetectionCheckpointer
from detectron2.config import get_cfg
from detectron2.data import DatasetCatalog, MetadataCatalog
from detectron2.data.build import build_detection_test_loader
from detectron2.engine import DefaultPredictor, DefaultTrainer
from detectron2.evaluation import COCOEvaluator, inference_on_dataset
from detectron2.structures import BoxMode
from detectron2.utils.logger import setup_logger

from config.config import HOLE_KEYPOINT_CONFIG


def load_coco_keypoint_records(json_path, image_dir):
    with open(json_path, "r", encoding="utf-8") as f:
        coco = json.load(f)

    images = {item["id"]: item for item in coco["images"]}
    annotations_by_image = {}
    for annotation in coco["annotations"]:
        annotations_by_image.setdefault(annotation["image_id"], []).append(annotation)

    records = []
    for image_id, image in images.items():
        record = {
            "file_name": os.path.join(image_dir, image["file_name"]),
            "image_id": image_id,
            "height": image["height"],
            "width": image["width"],
            "annotations": [],
        }
        for annotation in annotations_by_image.get(image_id, []):
            obj = {
                "bbox": annotation["bbox"],
                "bbox_mode": BoxMode.XYWH_ABS,
                "category_id": 0,
                "iscrowd": annotation.get("iscrowd", 0),
                "keypoints": annotation["keypoints"],
                "num_keypoints": annotation.get("num_keypoints", len(annotation["keypoints"]) // 3),
            }
            if "segmentation" in annotation:
                obj["segmentation"] = annotation["segmentation"]
            record["annotations"].append(obj)
        records.append(record)
    return records


def register_hole_dataset(dataset_dir):
    image_dir = os.path.join(dataset_dir, "images")
    for split in ("train", "val"):
        name = f"hole_grasp_{split}"
        json_path = os.path.join(dataset_dir, f"{split}.json")
        DatasetCatalog.register(name, lambda json_path=json_path, image_dir=image_dir: load_coco_keypoint_records(json_path, image_dir))
        MetadataCatalog.get(name).set(
            thing_classes=HOLE_KEYPOINT_CONFIG["class_names"],
            keypoint_names=HOLE_KEYPOINT_CONFIG["keypoint_names"],
            keypoint_flip_map=HOLE_KEYPOINT_CONFIG["keypoint_flip_map"],
        )


def setup_config(dataset_dir=None, output_dir=None, model_path=None):
    cfg = get_cfg()
    cfg.merge_from_file(model_zoo.get_config_file(HOLE_KEYPOINT_CONFIG["base_model"]))
    cfg.DATASETS.TRAIN = ("hole_grasp_train",)
    cfg.DATASETS.TEST = ("hole_grasp_val",)
    cfg.DATALOADER.NUM_WORKERS = HOLE_KEYPOINT_CONFIG["num_workers"]
    cfg.MODEL.ROI_HEADS.NUM_CLASSES = HOLE_KEYPOINT_CONFIG["num_classes"]
    cfg.MODEL.ROI_KEYPOINT_HEAD.NUM_KEYPOINTS = len(HOLE_KEYPOINT_CONFIG["keypoint_names"])
    cfg.MODEL.ROI_HEADS.SCORE_THRESH_TEST = HOLE_KEYPOINT_CONFIG["confidence_threshold"]
    cfg.MODEL.DEVICE = HOLE_KEYPOINT_CONFIG["device"]
    cfg.MODEL.WEIGHTS = model_path or model_zoo.get_checkpoint_url(HOLE_KEYPOINT_CONFIG["pretrained_weights"])
    cfg.SOLVER.IMS_PER_BATCH = HOLE_KEYPOINT_CONFIG["batch_size"]
    cfg.SOLVER.BASE_LR = HOLE_KEYPOINT_CONFIG["learning_rate"]
    cfg.SOLVER.MAX_ITER = HOLE_KEYPOINT_CONFIG["max_iter"]
    cfg.SOLVER.CHECKPOINT_PERIOD = HOLE_KEYPOINT_CONFIG["checkpoint_period"]
    cfg.TEST.EVAL_PERIOD = HOLE_KEYPOINT_CONFIG["eval_period"]
    cfg.OUTPUT_DIR = output_dir or HOLE_KEYPOINT_CONFIG["output_dir"]
    os.makedirs(cfg.OUTPUT_DIR, exist_ok=True)
    return cfg


class HoleKeypointTrainer(DefaultTrainer):
    @classmethod
    def build_evaluator(cls, cfg, dataset_name, output_folder=None):
        if output_folder is None:
            output_folder = os.path.join(cfg.OUTPUT_DIR, "inference")
        return COCOEvaluator(dataset_name, cfg, False, output_folder)


def train(args):
    setup_logger()
    register_hole_dataset(args.dataset_dir)
    cfg = setup_config(args.dataset_dir, args.output_dir, args.model_path)
    trainer = HoleKeypointTrainer(cfg)
    trainer.resume_or_load(resume=args.resume)
    trainer.train()


def evaluate(args):
    setup_logger()
    register_hole_dataset(args.dataset_dir)
    cfg = setup_config(args.dataset_dir, args.output_dir, args.model_path)
    predictor = DefaultPredictor(cfg)
    evaluator = COCOEvaluator("hole_grasp_val", cfg, False, output_dir=os.path.join(cfg.OUTPUT_DIR, "eval"))
    val_loader = build_detection_test_loader(cfg, "hole_grasp_val")
    result = inference_on_dataset(predictor.model, val_loader, evaluator)
    print(result)


def main():
    parser = argparse.ArgumentParser(description="Train/evaluate hole keypoint model")
    parser.add_argument("--mode", choices=["train", "eval"], default="train")
    parser.add_argument("--dataset-dir", default=HOLE_KEYPOINT_CONFIG["dataset_dir"])
    parser.add_argument("--output-dir", default=HOLE_KEYPOINT_CONFIG["output_dir"])
    parser.add_argument("--model-path", default=None)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()

    if args.mode == "train":
        train(args)
    else:
        evaluate(args)


if __name__ == "__main__":
    main()

