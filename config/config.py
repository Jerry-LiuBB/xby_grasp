import os

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ROBOT_CONFIG = {
    "host": "192.168.1.18",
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

# The gripper is a single CAN servo motor driven in speed mode.  Verified on
# site with the USBCANFD-200U (ZCANPRO): +10 RPM closes the fingers and
# -10 RPM releases them.  There is no position/limit feedback in the supplied
# protocol, so open/close runs for a fixed travel time and then commands
# 0 RPM (the controller requires the 0 RPM stop ~1 s after closing to avoid
# stalling the motor).
GRIPPER_CONFIG = {
    "open_speed_rpm": -10,
    "close_speed_rpm": 10,
    "open_duration_s": 1.0,
    "close_duration_s": 1.0,
}

# CAN frames from docs/电机速度控制指令.xlsx.
#   0x001  02 49 00  close IAP online update   -> 0x101 02 49 01
#   0x001  02 30 02  enter speed mode          -> 0x101 02 30 01
#   0x301  int32 LE  speed in 0.002 RPM units, cyclic every 20 ms
#   0x501  feedback, printed/recorded for diagnostics
# Arbitration 1 Mbps / data 5 Mbps means CAN FD must be enabled on the adapter.
GRIPPER_CAN_CONFIG = {
    "enabled": True,
    # CAN backend: "zlgcan" uses the bundled zlgcan-driver (USBCANFD-200U,
    # 64-bit zlgcan.dll under .pydeps_cam/zlgcan_library); "pcan"/"socketcan"
    # etc. go through python-can's standard interfaces.
    "interface": "zlgcan",
    "channel": 0,
    "device_type": 41,  # ZCAN_USBCANFD_200U
    "device_index": 0,
    "bitrate": 1_000_000,
    "fd": True,
    "data_bitrate": 5_000_000,
    "resistance": 1,  # 120R terminal resistor on for the ZLG adapter
    "command_id": 0x001,
    "ack_id": 0x101,
    "speed_id": 0x301,
    "feedback_id": 0x501,
    # 10 RPM is encoded as 0x00001388 (5000 decimal): 500 raw units per RPM.
    "raw_per_rpm": 500.0,
    "command_period_s": 0.02,
    "handshake_timeout_s": 1.0,
    "receive_timeout_s": 0.1,
    # Keep sending 0 RPM for this long before closing the cyclic sender.
    "stop_hold_s": 0.1,
    # Extra python-can Bus keyword arguments, e.g. data timing/sample point.
    "bus_kwargs": {},
}

# The 20261203 sample-can interface switches the arm tool-end power output to
# 24 V for a fixed duration, then back to 0 V.  Implemented through
# rm_set_tool_voltage (0=0V 1=5V 2=12V 3=24V).  Verified mapping:
#   motor1_extend 1000ms / motor2_extend 1500ms / unlock 2000ms /
#   motor1_retract 2500ms / motor2_retract 3000ms
SAMPLE_CAN_CONFIG = {
    "voltage_type": 3,       # ON level: 24 V
    "voltage_off_type": 0,   # idle level: output off
    "actions": {
        "none": {"duration_ms": 0},
        "motor1_extend": {"duration_ms": 1000},
        "motor2_extend": {"duration_ms": 1500},
        "unlock": {"duration_ms": 2000},
        "motor1_retract": {"duration_ms": 2500},
        "motor2_retract": {"duration_ms": 3000},
    },
    "operation_timeout_s": 10.0,
}

# Optional supplier MQTT-to-CAN gateway retained for the light device only;
# the gripper no longer uses it.
CAN_GATEWAY_CONFIG = {
    "enabled": False,
    "host": "127.0.0.1",
    "port": 1883,
    "username": None,
    "password": None,
    "keepalive_s": 30,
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
    # Continuous jog: each jog message carries six lever states.  Angular
    # speed = manual_jog_deg_per_s_per_percent * speed_percent degrees/second.
    # Frames stream over movej_fd (CANFD transparent transmission) at 50 ms
    # (20 Hz); low follow is used because high follow requires <= 10 ms.
    "manual_jog_period_s": 0.05,
    "manual_jog_deg_per_s_per_percent": 0.2,
    "manual_jog_max_step_deg": 0.60,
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
