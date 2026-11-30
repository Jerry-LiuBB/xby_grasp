import cv2
import time
import sys
import os
import numpy as np

sys.path.append(os.path.dirname(os.path.abspath(__file__)))

from config.config import GRASP_CONFIG, OBJECT_CONFIG, DEBUG_CONFIG


def legacy_main():
    from camera.realsense_camera import RealSenseCamera
    from robot.realman_robot import RealManRobot
    from gripper.gripper import Gripper
    from vision.object_detection import ObjectDetector
    from utils.coordinate_transform import CoordinateTransform
    camera = RealSenseCamera()
    robot = RealManRobot()
    gripper = Gripper()
    detector = ObjectDetector()
    transform = CoordinateTransform()

    print("Initializing camera...")
    try:
        camera.init()
        if hasattr(detector, "set_depth_scale"):
            detector.set_depth_scale(camera.get_depth_scale())
        print("Camera initialized successfully")
    except Exception as e:
        print(f"Failed to initialize camera: {e}")
        return

    print("Initializing Detectron2 detector...")
    try:
        detector.init_detector()
        print("Detectron2 detector initialized successfully")
    except Exception as e:
        print(f"Failed to initialize detector: {e}")
        camera.stop()
        return

    print("Connecting to robot...")
    if not robot.connect():
        print("Failed to connect to robot")
        camera.stop()
        return
    print("Robot connected successfully")

    print("Connecting to gripper...")
    if not gripper.connect():
        print("Failed to connect to gripper")
        robot.disconnect()
        camera.stop()
        return
    print("Gripper connected successfully")

    gripper.set_rm_plus_mode(115200)
    time.sleep(0.5)

    try:
        while True:
            print("\n--- Detecting object ---")
            color_image, depth_image, colorized_depth = camera.get_frames()

            if color_image is None or depth_image is None:
                print("Failed to get frames")
                time.sleep(1)
                continue

            result = detector.detect_object(color_image, depth_image)

            if DEBUG_CONFIG["show_image"]:
                annotated_image = detector.draw_detection(color_image.copy(), result)
                cv2.imshow("Detection", annotated_image)
                cv2.imshow("Depth", colorized_depth)

            key = cv2.waitKey(1)
            if key == 27:
                break

            if not result["detected"]:
                print("Object not detected, retrying...")
                time.sleep(1)
                continue

            print(f"Object detected at center: {result['center']}, depth: {result['depth']:.3f}m, score: {result['score']:.2f}")

            pose_estimate = detector.estimate_pose(result, depth_image)
            if pose_estimate is not None:
                print(f"Pose estimate: position={pose_estimate['position']}, orientation={pose_estimate['orientation']}")

            use_center = result.get("contour_center", result["center"])

            robot_point = transform.pixel_to_robot(
                use_center[0],
                use_center[1],
                result["depth"]
            )

            if robot_point is None:
                print("Failed to transform coordinates")
                time.sleep(1)
                continue

            print(f"Robot coordinates: {robot_point}")

            target_orientation = [0.0, 0.0, 0.0]
            if pose_estimate is not None:
                target_orientation = [
                    pose_estimate["orientation"]["roll"],
                    pose_estimate["orientation"]["pitch"],
                    pose_estimate["orientation"]["yaw"],
                ]

            target_pose = [
                robot_point[0],
                robot_point[1],
                robot_point[2],
                target_orientation[0],
                target_orientation[1],
                target_orientation[2],
            ]

            approach_pose = transform.apply_offset(target_pose, offset_z=GRASP_CONFIG["approach_offset"])
            grasp_pose = transform.apply_offset(target_pose, offset_z=OBJECT_CONFIG["grip_offset_z"])
            retract_pose = transform.apply_offset(target_pose, offset_z=GRASP_CONFIG["retract_offset"])
            lift_pose = transform.apply_offset(target_pose, offset_z=GRASP_CONFIG["lift_offset"])

            print("Opening gripper...")
            gripper.open()
            time.sleep(1)

            print(f"Moving to approach position: {approach_pose}")
            success = robot.movel(approach_pose, v=30)
            if not success:
                print("Failed to move to approach position")
                continue

            print(f"Moving to grasp position: {grasp_pose}")
            success = robot.movel(grasp_pose, v=20)
            if not success:
                print("Failed to move to grasp position")
                continue

            print("Closing gripper...")
            gripper.close()
            time.sleep(2)

            print(f"Lifting object: {lift_pose}")
            success = robot.movel(lift_pose, v=25)
            if not success:
                print("Failed to lift object")
                continue

            print("Grasp completed successfully!")

            print("Press Enter to release object or ESC to exit...")
            while True:
                key = cv2.waitKey(1)
                if key == 13:
                    print("Releasing object...")
                    gripper.open()
                    time.sleep(1)
                    break
                elif key == 27:
                    print("Exiting...")
                    gripper.open()
                    time.sleep(1)
                    return

            print("Returning to home position...")
            home_pose = [0.3, 0.0, 0.4, 0.0, 0.0, 0.0]
            robot.movel(home_pose, v=30)

    except KeyboardInterrupt:
        print("Interrupted by user")
    finally:
        print("Cleaning up...")
        gripper.open()
        time.sleep(1)
        gripper.disconnect()
        robot.disconnect()
        camera.stop()
        cv2.destroyAllWindows()


def main():
    import argparse
    from utils.qr_grasp import DEFAULT_QR_CONFIG
    parser = argparse.ArgumentParser(description="QR can localization preview; use MQTT service for grasp commands")
    parser.add_argument("--vision", choices=["qr", "model"], default="qr")
    parser.add_argument("--qr-config", default=str(DEFAULT_QR_CONFIG))
    args = parser.parse_args()
    if args.vision == "model":
        legacy_main()
    else:
        from scripts.qr_tool import preview
        from types import SimpleNamespace
        preview(SimpleNamespace(config=args.qr_config, image=None, robot=False, payload=None,
                                observation_dir=os.path.join(os.path.dirname(__file__), "dataset", "qr_observations")))


if __name__ == "__main__":
    main()
