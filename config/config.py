import os

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ROBOT_CONFIG = {
    "host": "192.168.1.10",
    "port": 8080,
    "timeout": 10,
    "sdk_timeout_ms": 10000,
    "sdk_log_level": 3,
    "run_mode": None,
    "default_speed": 30,
    "default_blend_radius": 0,
    "default_block": 1,
    "joint_unit": "deg",
}

CAMERA_CONFIG = {
    "width": 848,
    "height": 480,
    # Confirmed with the hardware integrator: D435 depth stream uses
    # 848x480@90fps for the initial deployment.  Keep the color stream at a
    # separately configurable supported rate because D435 color modes do not
    # necessarily expose 90fps at this resolution.
    "fps": 90,
    "depth_fps": 90,
    "color_fps": 30,
    "colorizer_scheme": 9,
    "min_distance": 0.2,
    "max_distance": 1.73,
    # Intel RealSense visual preset.  Keep this as High Accuracy for depth
    # localization; the preset name is matched against the device's actual
    # option description in realsense_camera.py.
    "preset": "High Accuracy",
    "enable_spatial_filter": True,
    "enable_temporal_filter": True,
    # Keep false for this project: the target contains real structural holes,
    # and filling invalid hole pixels would fabricate a surface depth.
    "enable_hole_filling": False,
    "spatial_filter_magnitude": 2,
    "spatial_filter_alpha": 0.5,
    "spatial_filter_delta": 20,
    "temporal_filter_alpha": 0.4,
    "temporal_filter_delta": 20,
}

GRIPPER_CONFIG = {
    "open_angle": 0,
    "close_angle": 5000,
    "default_speed": 50,
}

# The confirmed hardware interface exposes both the gripper and the light
# through the supplier's MQTT-to-CAN gateway.  The concrete gateway topics and
# payloads are deployment values and must be injected by the hardware adapter;
# the runtime must never fall back to the old direct TCP gripper protocol.
CAN_GATEWAY_CONFIG = {
    "enabled": False,
    "host": "127.0.0.1",
    "port": 1883,
    "username": None,
    "password": None,
    "keepalive_s": 30,
    "gripper_command_topic": None,
    "gripper_response_topic": None,
    "light_command_topic": None,
    "light_response_topic": None,
    "response_timeout_s": 5.0,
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

# Operation mode and manual motion safety defaults.  The MQTT service starts in
# automatic mode; manual joint commands are accepted only after an explicit
# switch to manual mode.
MODE_CONFIG = {
    "default_mode": "auto",
    "allowed_modes": ["auto", "manual"],
    "manual_joint_unit": "deg",
    "manual_default_speed": 10,
    "manual_min_speed": 1,
    "manual_max_speed": 30,
    "manual_joint_count": 6,
}

DETECTRON2_CONFIG = {
    "base_model": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",
    "confidence_threshold": 0.7,
    "device": "cuda",
    "num_classes": 2,
    "class_names": ["sample_can", "solid_sample"],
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

HOLE_KEYPOINT_CONFIG = {
    "base_model": "COCO-Keypoints/keypoint_rcnn_R_50_FPN_3x.yaml",
    "pretrained_weights": "COCO-Keypoints/keypoint_rcnn_R_50_FPN_3x.yaml",
    "dataset_dir": os.path.join(PROJECT_ROOT, "dataset", "hole_grasp"),
    "output_dir": os.path.join(PROJECT_ROOT, "models", "hole_keypoint"),
    "model_path": os.path.join(PROJECT_ROOT, "models", "hole_keypoint", "model_final.pth"),
    "metadata_name": "hole_grasp_train",
    "device": "cuda",
    "num_classes": 1,
    "class_names": ["hole_grasp_object"],
    "keypoint_names": [
        "left_hole_center",
        "right_hole_center",
        "plate_top_left",
        "plate_top_right",
        "plate_bottom_left",
        "plate_bottom_right",
        "cylinder_top_center",
        "cylinder_bottom_center",
    ],
    "keypoint_flip_map": [
        ("left_hole_center", "right_hole_center"),
        ("plate_top_left", "plate_top_right"),
        ("plate_bottom_left", "plate_bottom_right"),
    ],
    "left_hole_keypoint": "left_hole_center",
    "right_hole_keypoint": "right_hole_center",
    "normal_reference_keypoints": [
        "plate_top_left",
        "plate_top_right",
        "plate_bottom_left",
        "plate_bottom_right",
    ],
    "confidence_threshold": 0.7,
    "keypoint_score_threshold": 0.6,
    "num_workers": 4,
    "batch_size": 2,
    "learning_rate": 0.00025,
    "max_iter": 6000,
    "eval_period": 500,
    "checkpoint_period": 500,
}

HOLE_GRASP_CONFIG = {
    "approach_distance_m": 0.08,
    "insert_distance_m": 0.015,
    "retreat_distance_m": 0.12,
    "min_hole_distance_m": 0.03,
    "max_hole_distance_m": 0.35,
    "default_approach_normal_robot": [1.0, 0.0, 0.0],
}

MQTT_CONFIG = {
    "host": "127.0.0.1",
    "port": 1883,
    "module_id": "trm-001",
    "client_id": None,
    "topic_base": "xby/target_recognition/v1",
    "username": None,
    "password": None,
    "keepalive_s": 30,
    "clean_session": True,
    "heartbeat_interval_s": 2,
}
