"""Generate ordinary QR labels, preview poses, and calibrate eye-in-hand grasp."""
import argparse
from datetime import datetime, timezone
import json
from html import escape
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np

from utils.qr_grasp import (DEFAULT_QR_CONFIG, camera_marker_in_base, load_config,
                            plan_grasp, read_robot_pose, save_config, set_marker_size,
                            tcp_pose_from_sdk, teach_center_tcp, teach_marker_tcp,
                            validate_observation)
from utils.rigid_transform import inverse, pose_difference, pose_to_transform, transform
from vision.qr_pose import QRPoseDetector


ROOT = Path(__file__).resolve().parents[1]


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as target:
        json.dump(value, target, ensure_ascii=False, indent=2)


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_image(path, image):
    path = Path(path)
    ok, encoded = cv2.imencode(path.suffix, image)
    if not ok:
        raise ValueError(f"Cannot encode {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as target:
        target.write(encoded.tobytes())


def generate(args):
    if not np.isfinite(args.print_side_mm) or not 0 < args.print_side_mm <= 30:
        raise ValueError("Printed label must fit the available 30 mm square")
    config = load_config(args.config)
    out = Path(args.output_dir)
    sizes = {}
    labels = []
    for index, payload in enumerate(config["cans"], 1):
        parameters = cv2.QRCodeEncoder_Params()
        parameters.correction_level = cv2.QRCodeEncoder_CORRECT_LEVEL_H
        raw = cv2.QRCodeEncoder_create(parameters).encode(payload)
        yy, xx = np.where(raw < 128)
        symbol = raw[yy.min():yy.max()+1, xx.min():xx.max()+1]
        modules = symbol.shape[0]
        label = cv2.copyMakeBorder(symbol, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        side = modules + 8
        cells = "".join(f'<rect x="{x+4}" y="{y+4}" width="1" height="1"/>'
                        for y, x in zip(*np.where(symbol < 128)))
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{args.print_side_mm:g}mm" '
               f'height="{args.print_side_mm:g}mm" viewBox="0 0 {side} {side}" shape-rendering="crispEdges">'
               f'<title>{escape(payload)}</title><rect width="{side}" height="{side}" fill="white"/>'
               f'<g fill="black">{cells}</g></svg>')
        out.mkdir(parents=True, exist_ok=True)
        with (out / f"can_{index}.svg").open("x", encoding="utf-8") as target:
            target.write(svg)
        labels.append(f'<figure>{svg}<figcaption>{escape(payload)} / {args.print_side_mm:g} mm</figcaption></figure>')
        label = cv2.resize(label, None, fx=24, fy=24, interpolation=cv2.INTER_NEAREST)
        filename = f"can_{index}.png"
        write_image(out / filename, label)
        sizes[payload] = {"filename": filename, "printed_total_side_mm": args.print_side_mm,
                          "svg_filename": f"can_{index}.svg", "error_correction": "H",
                          "quiet_zone_modules": 4, "symbol_modules": modules,
                          "nominal_marker_size_m": args.print_side_mm / 1000 * modules / (modules+8)}
    write_json(out / "print_sizes.json", sizes)
    sheet = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>双罐二维码打印页</title>'
             '<style>@page{size:A4;margin:20mm}body{font-family:Arial,sans-serif}figure{display:inline-block;'
             'margin:10mm 15mm 10mm 0;text-align:center}figcaption{margin-top:5mm;font-size:12px}'
             'svg{display:block}p{font-size:14px}</style><h1>采样罐二维码</h1>'
             '<p>打印选择“实际大小 / 100%”，关闭“适合页面”。每个完整白色方块应为指定毫米尺寸。</p>'
             '<p>保留四周白边，贴于平整、无反光区域。贴好后测量码区外边长，再设置实际尺寸。</p>'
             + ''.join(labels) + '</html>')
    with (out / "print.html").open("x", encoding="utf-8") as target:
        target.write(sheet)
    print(json.dumps(sizes, indent=2))
    print(f"Print print.html or SVG at actual size: {args.print_side_mm:g} x {args.print_side_mm:g} mm including white border.")
    print("Measure the actual black symbol boundary; record it with set-size before calibration.")


def connect_robot():
    from robot.realman_robot import RealManRobot
    robot = RealManRobot()
    if not robot.connect():
        raise ValueError("Cannot connect to robot for pose readback")
    return robot


def preview(args):
    config = load_config(args.config)
    detector = QRPoseDetector(config["cans"], config.get("detector"))
    camera = robot = None
    try:
        if args.image:
            image = cv2.imdecode(np.fromfile(args.image, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("Cannot read input image")
            calibration = read_json(args.intrinsics) if args.intrinsics else None
            if calibration and (calibration["width"] != image.shape[1] or calibration["height"] != image.shape[0]):
                raise ValueError("Intrinsics resolution does not match image")
            detections = detector.detect(image, calibration["camera_matrix"] if calibration else None,
                                         calibration["distortion_coefficients"] if calibration else None,
                                         distortion_model=calibration.get("distortion_model") if calibration else None)
            print(json.dumps(detections, indent=2))
            if args.output:
                write_image(args.output, detector.draw(image, detections))
            return
        from camera.realsense_camera import RealSenseCamera
        camera = RealSenseCamera(color_size=(1280, 720))
        camera.init()
        calibration = camera.get_color_calibration()
        print("Actual color calibration:", json.dumps(calibration))
        if args.robot:
            robot = connect_robot()  # readback only; no move commands
        print("QR Preview: S saves an observation, Q/ESC quits. Robot readback does not move the arm.")
        last_report = 0
        while True:
            before = read_robot_pose(robot, config) if robot else None
            color, depth, _ = camera.get_frames()
            after = read_robot_pose(robot, config) if robot else None
            if color is None or depth is None:
                continue
            detections = detector.detect(color, calibration["camera_matrix"],
                                         calibration["distortion_coefficients"], depth, camera.get_depth_scale(),
                                         distortion_model=calibration.get("distortion_model"))
            if time.monotonic() - last_report >= 0.5:
                for item in detections:
                    if item.get("pose_valid") and (not args.payload or item["payload"] == args.payload):
                        x, y, z = item["translation_m"]
                        roll, pitch, yaw = item["rotation_rpy_deg"]
                        print(f"{item['payload']}: X={x:.4f} Y={y:.4f} Z={z:.4f} m  "
                              f"Range={item['range_m']:.4f} m  RPY=({roll:.1f}, {pitch:.1f}, {yaw:.1f}) deg", flush=True)
                last_report = time.monotonic()
            display = detector.draw(color, detections, calibration["camera_matrix"])
            cv2.putText(display, "S: Save observation   Q: Quit", (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
            cv2.imshow("QR Preview", display)
            key = cv2.waitKey(1) & 0xff
            if key in (ord('q'), ord('Q'), 27) or cv2.getWindowProperty("QR Preview", cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord('s'), ord('S')):
                try:
                    selected = detector.select(detections, args.payload)
                    if robot:
                        distance, angle = pose_difference(pose_to_transform(before), pose_to_transform(after))
                        if distance > 0.0005 or angle > 0.2:
                            raise ValueError("Stop the arm before saving a calibration observation")
                    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    out = Path(args.observation_dir) / stamp
                    observation = {"timestamp": datetime.now(timezone.utc).isoformat(),
                                   "detection": selected, "robot_pose": after,
                                   "robot_pose_frame": config["robot_pose_frame"],
                                   "marker_size_m": config["cans"][selected["payload"]]["marker_size_m"],
                                   "color_calibration": calibration, "depth_scale": camera.get_depth_scale()}
                    write_image(out/"color.jpg", color)
                    write_image(out/"depth.png", depth)
                    write_json(out/"observation.json", observation)
                    print("Saved:", out/"observation.json", flush=True)
                    print(json.dumps(selected, indent=2), flush=True)
                except ValueError as exc:
                    print("Observation not saved:", exc, flush=True)
    finally:
        if robot:
            robot.disconnect()
        if camera:
            camera.stop()
        cv2.destroyAllWindows()


def compute_handeye(config, observations, output_path):
    """Solve T_flange_camera from saved observations and write the config."""
    if len(observations) < 6:
        raise ValueError("Capture at least six stationary observations from varied arm rotations")
    flange_tcp = transform(config.get("T_flange_tcp"), "T_flange_tcp")
    payloads = {o["detection"]["payload"] for o in observations}
    if len(payloads) != 1:
        raise ValueError("Hand-eye samples must observe the same fixed QR target")
    payload = next(iter(payloads))
    can = config["cans"][payload]
    if can.get("size_verified") is not True:
        raise ValueError("Measure and verify the symbol size first")
    robots, markers = [], []
    for observation in observations:
        if not observation["detection"].get("pose_valid") or observation["robot_pose_frame"] != config["robot_pose_frame"]:
            raise ValueError("Invalid observation pose or frame")
        if not np.isclose(observation["marker_size_m"], can["marker_size_m"], rtol=0, atol=1e-8):
            raise ValueError("Hand-eye sample marker size mismatch")
        robot = pose_to_transform(observation["robot_pose"])
        if config["robot_pose_frame"] == "tcp":
            robot = robot @ inverse(flange_tcp)
        robots.append(robot)
        markers.append(transform(observation["detection"]["T_camera_marker"]))
    rotations = [cv2.Rodrigues(r[:3,:3] @ robots[0][:3,:3].T)[0].reshape(3) for r in robots[1:]]
    if np.linalg.svd(np.asarray(rotations), compute_uv=False)[1] < 0.1:
        raise ValueError("Insufficient rotation diversity; rotate around at least two independent axes")
    rotation, translation = cv2.calibrateHandEye(
        [r[:3,:3] for r in robots], [r[:3,3] for r in robots],
        [m[:3,:3] for m in markers], [m[:3,3] for m in markers], method=cv2.CALIB_HAND_EYE_PARK)
    candidate = np.eye(4)
    candidate[:3,:3], candidate[:3,3] = rotation, np.asarray(translation).reshape(3)
    candidate = transform(candidate, "computed hand-eye transform")
    fixed_markers = [robot @ candidate @ marker for robot,marker in zip(robots,markers)]
    deviations = [pose_difference(fixed_markers[0], marker) for marker in fixed_markers[1:]]
    max_distance, max_angle = max(d[0] for d in deviations), max(d[1] for d in deviations)
    if max_distance > 0.005 or max_angle > 2:
        raise ValueError(f"Hand-eye consistency failed: {max_distance:.4f} m, {max_angle:.2f} deg; keep target fixed and recapture")
    config["T_flange_camera"] = candidate.tolist()
    config["calibration_version"] = "handeye_" + datetime.now().strftime("%Y%m%d_%H%M%S")
    config["motion"]["enabled"] = False
    for can in config["cans"].values():
        can["calibrated"] = False
        can["T_marker_tcp"] = None
        can["T_center_tcp"] = None
    save_config(output_path, config)
    return candidate, max_distance, max_angle


def handeye(args):
    config = load_config(args.config)
    observations = [read_json(path) for path in args.observations]
    candidate, max_distance, max_angle = compute_handeye(config, observations, args.output_config)
    print("T_flange_camera:", candidate.tolist())
    print("Max sample discrepancy:", max_distance, "m", max_angle, "deg")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(DEFAULT_QR_CONFIG))
    sub = parser.add_subparsers(dest="command", required=True)
    gen = sub.add_parser("generate")
    gen.add_argument("--output-dir", default=str(ROOT/"assets/qr"))
    gen.add_argument("--print-side-mm", type=float, default=30)
    view = sub.add_parser("preview")
    view.add_argument("--image")
    view.add_argument("--intrinsics")
    view.add_argument("--output")
    view.add_argument("--robot", action="store_true")
    view.add_argument("--payload")
    view.add_argument("--observation-dir", default=str(ROOT/"dataset/qr_observations"))
    size = sub.add_parser("set-size")
    size.add_argument("--payload", required=True)
    size.add_argument("--symbol-size-mm", required=True, type=float)
    size.add_argument("--output-config", required=True)
    pose = sub.add_parser("read-pose")
    pose.add_argument("--output", required=True)
    teach = sub.add_parser("teach")
    teach.add_argument("--payload", required=True)
    teach.add_argument("--observation", required=True)
    teach.add_argument("--target-pose", required=True, help="JSON from read-pose at the correctly taught grasp")
    teach.add_argument("--output-config", required=True)
    hand = sub.add_parser("handeye")
    hand.add_argument("--observations", nargs="+", required=True)
    hand.add_argument("--output-config", required=True)
    plan = sub.add_parser("plan", help="Review a recorded observation's TCP plan without connecting or moving")
    plan.add_argument("--observation", required=True)
    plan.add_argument("--output")
    args = parser.parse_args()
    if args.command == "generate":
        generate(args)
    elif args.command == "preview":
        preview(args)
    elif args.command == "handeye":
        handeye(args)
    elif args.command == "plan":
        config = load_config(args.config)
        observation = read_json(args.observation)
        detection = observation["detection"]
        # Reuse teaching validation so a record with a different size or robot
        # frame cannot be combined with the current calibration.
        validate_observation(config, detection["payload"], observation)
        result = plan_grasp(config, detection, observation["robot_pose"])
        if args.output:
            write_json(args.output, result)
        print(json.dumps(result, indent=2))
    elif args.command == "read-pose":
        config = load_config(args.config)
        robot = connect_robot()
        try:
            raw = robot.get_current_pose()
            pose_to_transform(raw)
            pose = tcp_pose_from_sdk(config, raw)
            write_json(args.output, {"tcp_pose": pose, "unit": "m_rad",
                                     "raw_sdk_pose": raw, "timestamp": time.time()})
            print("Saved gripper TCP pose:", args.output)
        finally:
            robot.disconnect()
    else:
        config = load_config(args.config)
        can = config["cans"][args.payload]
        if args.command == "set-size":
            set_marker_size(config, args.payload, args.symbol_size_mm)
        else:
            target = read_json(args.target_pose)
            if target.get("unit") != "m_rad":
                raise ValueError("Target TCP pose must use meters/radians")
            can["T_center_tcp"] = teach_center_tcp(config, args.payload, read_json(args.observation), target["tcp_pose"]).tolist()
            can["T_marker_tcp"] = None
            can["calibrated"] = True
        config["motion"]["enabled"] = False
        config["calibration_version"] = "qr_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        save_config(args.output_config, config)
        print("Saved calibration config:", args.output_config, "(motion disabled)")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError) as exc:
        raise SystemExit(str(exc)) from exc
