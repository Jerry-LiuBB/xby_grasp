import os

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ROBOT_CONFIG = {
    "host": "192.168.1.10",
    "port": 8080,
    "timeout": 10,
    "default_speed": 30,
    "default_blend_radius": 0,
}

CAMERA_CONFIG = {
    "width": 848,
    "height": 480,
    "fps": 30,
    "colorizer_scheme": 9,
    "min_distance": 0.2,
    "max_distance": 1.73,
    "preset": "HighDensity",
}

GRIPPER_CONFIG = {
    "open_angle": 0,
    "close_angle": 5000,
    "default_speed": 50,
}

CALIBRATION_CONFIG = {
    "camera_to_robot_transform": [
        [1.0, 0.0, 0.0, 0.3],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.5],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "intrinsic_matrix": [
        [617.173, 0.0, 321.376],
        [0.0, 617.339, 247.521],
        [0.0, 0.0, 1.0],
    ],
    "distortion_coefficients": [0.0, 0.0, 0.0, 0.0, 0.0],
}

OBJECT_CONFIG = {
    "target_height": 0.20,
    "target_diameter": 0.115,
    "target_radius": 0.0575,
    "grip_offset_z": 0.10,
}

GRASP_CONFIG = {
    "approach_offset": 0.15,
    "retract_offset": 0.15,
    "lift_offset": 0.20,
    "safe_height": 0.40,
}

DETECTRON2_CONFIG = {
    "base_model": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",
    "confidence_threshold": 0.7,
    "device": "cuda",
    "num_classes": 1,
    "class_names": ["target_object"],
    "target_class_id": 0,
    "custom_model_path": os.path.join(PROJECT_ROOT, "models", "model_final.pth"),
    "use_custom_model": True,
}

TRAIN_CONFIG = {
    "dataset_dir": os.path.join(PROJECT_ROOT, "dataset"),
    "output_dir": os.path.join(PROJECT_ROOT, "models"),
    "num_workers": 4,
    "batch_size": 2,
    "learning_rate": 0.00025,
    "num_epochs": 50,
    "eval_period": 5,
    "checkpoint_period": 5,
    "pretrained_weights": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",
}

DEBUG_CONFIG = {
    "show_image": True,
    "save_images": False,
    "image_save_path": os.path.join(PROJECT_ROOT, "images"),
    "log_level": "INFO",
}