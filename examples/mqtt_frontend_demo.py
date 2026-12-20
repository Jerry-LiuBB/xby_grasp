import argparse
import json
import os
import sys
import time
import uuid

try:
    import paho.mqtt.client as mqtt
except ImportError as exc:
    raise SystemExit("paho-mqtt is required. Install project requirements first.") from exc

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from communication.protocol import MqttEnvelope, TopicFactory


def main() -> None:
    parser = argparse.ArgumentParser(description="MQTT frontend demo for target recognition module")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--module-id", default="trm-001")
    parser.add_argument(
        "--task",
        choices=[
            "initialize",
            "set_auto",
            "set_manual",
            "manual_joint",
            "manual_jog",
            "sample_can",
            "recognize",
            "hole_recognize",
            "grasp",
            "hole_grasp",
        ],
        default="recognize",
    )
    parser.add_argument("--joints", nargs=6, type=float, help="Six joint targets for manual_joint; omit to use the manual_joint section of config/system.json")
    parser.add_argument(
        "--directions",
        nargs=6,
        default=["increase", "hold", "hold", "hold", "hold", "hold"],
        help="Six jog directions: increase/hold/decrease",
    )
    parser.add_argument(
        "--action",
        default="motor1_extend",
        choices=["none", "motor1_extend", "motor2_extend", "unlock", "motor1_retract", "motor2_retract"],
        help="Sample-can action",
    )
    parser.add_argument("--speed", type=int, default=10, help="Manual joint/jog speed percent")
    parser.add_argument("--target-id", help="QR payload, e.g. CAN_A or CAN_B, with the QR hardware backend")
    args = parser.parse_args()

    topics = TopicFactory(module_id=args.module_id)
    client = mqtt.Client(client_id=f"frontend-demo-{uuid.uuid4()}")

    def on_connect(client, userdata, flags, rc):
        print(f"connected rc={rc}")
        client.subscribe(f"{topics.prefix}/up/#", qos=1)

    def on_message(client, userdata, msg):
        print(f"\n[{msg.topic}]")
        print(json.dumps(json.loads(msg.payload.decode("utf-8")), ensure_ascii=False, indent=2))

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()
    time.sleep(1)

    if args.task == "initialize":
        topic = topics.control_request
        payload = {"command": "initialize", "timeout_ms": 30000, "parameters": {}}
    elif args.task in {"set_auto", "set_manual"}:
        topic = topics.mode_set_request
        payload = {"mode": "auto" if args.task == "set_auto" else "manual"}
    elif args.task == "manual_joint":
        topic = topics.manual_joint_request
        payload = {
            "joint_unit": "deg",
            "speed_percent": args.speed,
            "blend_radius_percent": 0,
            "block": True,
        }
        if args.joints is not None:
            payload["joints"] = args.joints
        # 不带 joints 时服务端读取 config/system.json 的 manual_joint 段
    elif args.task == "manual_jog":
        topic = topics.manual_jog_request
        payload = {
            "command_id": f"cmd-jog-{uuid.uuid4()}",
            "directions": args.directions,
            "speed_percent": args.speed,
            "timeout_ms": 15000,
        }
    elif args.task == "sample_can":
        topic = topics.sample_can_request
        payload = {
            "command_id": f"cmd-sample-{uuid.uuid4()}",
            "action": args.action,
            "timeout_ms": 15000,
        }
    elif args.task in {"recognize", "hole_recognize"}:
        topic = topics.recognize_request
        payload = {
            "task_id": f"task-{uuid.uuid4()}",
            "task_type": args.task,
            "target_id": args.target_id,
            "target_types": ["sample_can"],
            "recognition": {
                "min_confidence": 0.7,
                "max_targets": 5,
                "keypoint_min_confidence": 0.6,
                "need_depth": args.task == "hole_recognize",
                "need_grasp_pose": args.task == "hole_recognize",
            },
            "timeout_ms": 10000,
        }
    elif args.task == "grasp":
        topic = topics.grasp_request
        payload = {
            "task_id": f"task-{uuid.uuid4()}",
            "task_type": "grasp",
            "target_type": "sample_can",
            "target_id": args.target_id,
            "strategy": "auto",
            "grasp": {"approach_offset_m": 0.15, "lift_offset_m": 0.20, "speed_percent": 30},
            "timeout_ms": 60000,
        }
    else:
        topic = topics.grasp_request
        payload = {
            "task_id": f"task-{uuid.uuid4()}",
            "task_type": "hole_grasp",
            "target_type": "sample_can",
            "target_id": args.target_id,
            "strategy": "hole_pair",
            "grasp": {
                "need_second_detection": True,
                "approach_distance_m": 0.08,
                "insert_distance_m": 0.015,
                "retreat_distance_m": 0.12,
                "insert_speed_percent": 10,
                "move_speed_percent": 30,
                "max_retry_count": 5,
            },
            "timeout_ms": 60000,
        }

    envelope = MqttEnvelope(
        source="frontend",
        target="target_recognition",
        module_id=args.module_id,
        message_type="request",
        payload=payload,
    )
    client.publish(topic, envelope.to_json(), qos=1)
    time.sleep(5)
    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
