import os
import sys
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from detectron2 import model_zoo
from detectron2.engine import DefaultTrainer, DefaultPredictor, launch
from detectron2.config import get_cfg
from detectron2.data import MetadataCatalog, DatasetCatalog
from detectron2.evaluation import COCOEvaluator, inference_on_dataset
from detectron2.data.build import build_detection_test_loader
from detectron2.utils.logger import setup_logger
from detectron2.checkpoint import DetectionCheckpointer

import cv2
import numpy as np
import json
from config.config import DETECTRON2_CONFIG, TRAIN_CONFIG


class CustomTrainer(DefaultTrainer):
    @classmethod
    def build_evaluator(cls, cfg, dataset_name, output_folder=None):
        if output_folder is None:
            output_folder = os.path.join(cfg.OUTPUT_DIR, "inference")
        return COCOEvaluator(dataset_name, cfg, True, output_folder)


def get_dataset_dicts(dataset_dir, split="train"):
    json_file = os.path.join(dataset_dir, f"{split}.json")
    image_dir = os.path.join(dataset_dir, "images")

    with open(json_file, "r") as f:
        dataset_dicts = json.load(f)

    for record in dataset_dicts:
        filename = record["file_name"]
        record["file_name"] = os.path.join(image_dir, filename)

        for ann in record["annotations"]:
            ann["bbox_mode"] = 0
            category_id = ann.get("category_id", 0)
            if not isinstance(category_id, int) or not 0 <= category_id < DETECTRON2_CONFIG["num_classes"]:
                raise ValueError(
                    f"{filename}: category_id must be between 0 and "
                    f"{DETECTRON2_CONFIG['num_classes'] - 1}"
                )
            ann["category_id"] = category_id

    return dataset_dicts


def register_custom_dataset():
    dataset_dir = TRAIN_CONFIG["dataset_dir"]

    for d in ["train", "val"]:
        DatasetCatalog.register("custom_dataset_" + d, lambda d=d: get_dataset_dicts(dataset_dir, d))
        MetadataCatalog.get("custom_dataset_" + d).set(thing_classes=DETECTRON2_CONFIG["class_names"])

    MetadataCatalog.get("custom_dataset").set(thing_classes=DETECTRON2_CONFIG["class_names"])


def setup_config():
    cfg = get_cfg()

    cfg.merge_from_file(model_zoo.get_config_file(DETECTRON2_CONFIG["base_model"]))

    cfg.DATASETS.TRAIN = ("custom_dataset_train",)
    cfg.DATASETS.TEST = ("custom_dataset_val",)
    cfg.DATALOADER.NUM_WORKERS = TRAIN_CONFIG["num_workers"]

    cfg.MODEL.WEIGHTS = model_zoo.get_checkpoint_url(TRAIN_CONFIG["pretrained_weights"])

    cfg.SOLVER.IMS_PER_BATCH = TRAIN_CONFIG["batch_size"]
    cfg.SOLVER.BASE_LR = TRAIN_CONFIG["learning_rate"]
    cfg.SOLVER.MAX_ITER = TRAIN_CONFIG["num_epochs"] * 100

    cfg.MODEL.ROI_HEADS.NUM_CLASSES = DETECTRON2_CONFIG["num_classes"]

    cfg.TEST.EVAL_PERIOD = TRAIN_CONFIG["eval_period"] * 100

    cfg.OUTPUT_DIR = TRAIN_CONFIG["output_dir"]
    os.makedirs(cfg.OUTPUT_DIR, exist_ok=True)

    return cfg


def train():
    setup_logger()
    register_custom_dataset()

    cfg = setup_config()

    trainer = CustomTrainer(cfg)
    trainer.resume_or_load(resume=False)
    trainer.train()


def evaluate(model_path=None):
    setup_logger()
    register_custom_dataset()

    cfg = setup_config()

    if model_path is None:
        model_path = os.path.join(cfg.OUTPUT_DIR, "model_final.pth")

    cfg.MODEL.WEIGHTS = model_path
    cfg.MODEL.ROI_HEADS.SCORE_THRESH_TEST = 0.5

    predictor = DefaultPredictor(cfg)
    evaluator = COCOEvaluator("custom_dataset_val", cfg, False, output_dir=os.path.join(cfg.OUTPUT_DIR, "eval"))
    val_loader = build_detection_test_loader(cfg, "custom_dataset_val")

    result = inference_on_dataset(predictor.model, val_loader, evaluator)
    print("Evaluation result:", result)
    return result


def inference_single_image(image_path, model_path=None):
    setup_logger()
    register_custom_dataset()

    cfg = setup_config()

    if model_path is None:
        model_path = os.path.join(cfg.OUTPUT_DIR, "model_final.pth")

    cfg.MODEL.WEIGHTS = model_path
    cfg.MODEL.ROI_HEADS.SCORE_THRESH_TEST = DETECTRON2_CONFIG["confidence_threshold"]

    predictor = DefaultPredictor(cfg)
    img = cv2.imread(image_path)

    outputs = predictor(img)

    instances = outputs["instances"].to("cpu")
    print(f"Number of detections: {len(instances)}")
    print(f"Classes: {instances.pred_classes.numpy()}")
    print(f"Scores: {instances.scores.numpy()}")
    print(f"Boxes: {instances.pred_boxes.tensor.numpy()}")

    return outputs


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Train or evaluate custom Detectron2 model")
    parser.add_argument("--mode", choices=["train", "eval", "infer"], default="train", help="Mode")
    parser.add_argument("--model-path", type=str, default=None, help="Path to model weights")
    parser.add_argument("--image-path", type=str, default=None, help="Path to image for inference")

    args = parser.parse_args()

    if args.mode == "train":
        train()
    elif args.mode == "eval":
        evaluate(args.model_path)
    elif args.mode == "infer":
        if args.image_path is None:
            print("Please provide --image-path for inference")
            return
        inference_single_image(args.image_path, args.model_path)


if __name__ == "__main__":
    main()
