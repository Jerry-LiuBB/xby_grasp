"""面向现场客户的二维码标定向导（手动量尺寸 + 手动示教，不自动运动）。

流程：
  1. 实测二维码码区边长（卡尺），写入标定文件；
  2. 实测法兰到夹爪闭合中心距离（直尺），写入 T_flange_tcp；
  3. 手眼标定：手动拨杆把机械臂摆到 6 个以上不同姿态，逐个按 S 采集；
  4. 抓取示教：手动把夹爪摆到正确抓取位，按 S 采集并计算抓取偏移；
  5. 可选开启 motion.enabled，直接进入抓取测试。

全程只读取机械臂位姿，不会自动发送运动指令；移动机械臂请使用
`grasp_preview_app.py` 或 MQTT 手动点动接口。
"""
import argparse
import json
from datetime import datetime, timezone
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from utils.qr_grasp import (DEFAULT_QR_CONFIG, load_config, plan_grasp,  # noqa: E402
                            read_robot_pose, save_config, set_marker_size,
                            teach_center_tcp, tcp_pose_from_sdk)
from utils.rigid_transform import pose_difference, pose_to_transform  # noqa: E402
from vision.qr_pose import QRPoseDetector  # noqa: E402

DEFAULT_LOCAL = ROOT / "config" / "qr_grasp.local.json"


def ask(prompt, default=None):
    suffix = f" [{default}]" if default is not None else ""
    answer = input(f"{prompt}{suffix}: ").strip()
    return answer if answer else (default or "")


def ask_float(prompt, default=None):
    while True:
        answer = ask(prompt, None if default is None else f"{default:g}")
        try:
            return float(answer)
        except (TypeError, ValueError):
            print("请输入数字。")


def ask_yes(prompt, default=False):
    answer = ask(prompt + " (y/N)" if not default else prompt + " (Y/n)", "Y" if default else "N")
    return answer.strip().lower().startswith("y")


def apply_tcp_distance(config, distance_mm):
    """按实测距离更新法兰->夹爪闭合中心距离（保留 X/Y 偏移）。"""
    if not np.isfinite(distance_mm) or distance_mm <= 0:
        raise ValueError("TCP distance must be positive")
    if not config.get("T_flange_tcp"):
        config["T_flange_tcp"] = np.eye(4).tolist()
    config["T_flange_tcp"][2][3] = float(distance_mm) / 1000.0
    return config["T_flange_tcp"]


class Bench:
    """相机 + 机械臂只读连接，供采集帧与位姿使用。"""

    def __init__(self, config):
        self.config = config
        self.camera = None
        self.robot = None
        self.calibration = None
        self.detector = QRPoseDetector(config["cans"], config.get("detector"))

    def open(self):
        from camera.realsense_camera import RealSenseCamera
        from robot.realman_robot import RealManRobot

        size = tuple(self.config.get("camera", {}).get("color_size", (1280, 720)))
        self.camera = RealSenseCamera(color_size=size)
        self.camera.init()
        self.calibration = self.camera.get_color_calibration()
        self.robot = RealManRobot()
        if not self.robot.connect():
            raise RuntimeError("机械臂连接失败，请检查 config/system.json 的 robot.host 与网线")
        print(f"相机分辨率 {self.calibration['width']}x{self.calibration['height']}，机械臂已连接")

    def close(self):
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        if self.robot is not None:
            try:
                self.robot.disconnect()
            except Exception:
                pass
            self.robot = None
        if self.camera is not None:
            try:
                self.camera.stop()
            except Exception:
                pass
            self.camera = None


def _close_window(win):
    try:
        cv2.destroyWindow(win)
        cv2.waitKey(1)
    except Exception:
        pass


def _window_visible(win):
    try:
        return cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) >= 1
    except Exception:
        return False


def capture_loop(bench, payload, save_dir, single=False):
    """实时预览二维码；S/Enter 采集一帧，D 完成，Q 取消。"""
    config = bench.config
    can = config["cans"][payload]
    samples = []
    win = f"QR Calibration - {payload}"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    print("S/Enter 采集当前姿态，D 完成，Q 取消；采集前请松开拨杆并等机械臂停稳。")
    last_error = None
    shown = False
    while True:
        if shown and not _window_visible(win):
            print("采集窗口已关闭。")
            return samples, False
        try:
            before = read_robot_pose(bench.robot, config)
            color, depth, _ = bench.camera.get_frames()
            after = read_robot_pose(bench.robot, config)
            if color is None or depth is None:
                time.sleep(0.02)
                continue
            detections = bench.detector.detect(
                color, bench.calibration["camera_matrix"], bench.calibration["distortion_coefficients"],
                depth, bench.camera.get_depth_scale(),
                distortion_model=bench.calibration.get("distortion_model"))
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            if message != last_error:
                print(f"当前帧读取失败，稍后重试：{message}")
                last_error = message
            time.sleep(0.1)
            continue
        last_error = None
        display = bench.detector.draw(color, detections, bench.calibration["camera_matrix"])
        cv2.putText(display, f"{payload} samples={len(samples)}  S=save D=done Q=quit",
                    (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        try:
            cv2.imshow(win, display)
            shown = True
            key = cv2.waitKey(1) & 0xFF
        except cv2.error as exc:
            print(f"预览窗口异常关闭：{exc}")
            _close_window(win)
            return samples, False
        if not _window_visible(win) and key not in (ord("q"), ord("Q"), 27, ord("d"), ord("D")):
            print("采集窗口已关闭。")
            _close_window(win)
            return samples, False
        if key in (ord("q"), ord("Q"), 27):
            _close_window(win)
            return samples, False
        if key in (ord("d"), ord("D")):
            _close_window(win)
            return samples, True
        if key in (13, 10, ord("s"), ord("S")):
            try:
                selected = bench.detector.select(detections, payload)
                if not selected.get("pose_valid"):
                    raise ValueError("当前帧二维码位姿无效，调整距离/角度后重试")
                distance, angle = pose_difference(pose_to_transform(before), pose_to_transform(after))
                if distance > 0.0005 or angle > 0.2:
                    raise ValueError("机械臂未停稳，松开拨杆后重新采集")
                observation = {
                    "timestamp": datetime.now(timezone.utc).isoformat(),
                    "detection": selected,
                    "robot_pose": after,
                    "robot_pose_frame": config["robot_pose_frame"],
                    "marker_size_m": can["marker_size_m"],
                    "color_calibration": bench.calibration,
                    "depth_scale": bench.camera.get_depth_scale(),
                }
                path = save_dir / f"observation_{len(samples) + 1:02d}.json"
                path.write_text(json.dumps(observation, ensure_ascii=False, indent=2), encoding="utf-8")
                samples.append(observation)
                print(f"已采集 {len(samples)} 个样本：{path}")
                if single:
                    _close_window(win)
                    return samples, True
            except (ValueError, KeyError) as exc:
                print("未采集：", exc)


def calibrate_handeye(bench, config, config_path, payload):
    import qr_tool

    while True:
        save_dir = (ROOT / "dataset" / "qr_observations"
                    / ("calib_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
        save_dir.mkdir(parents=True, exist_ok=True)
        samples, done = capture_loop(bench, payload, save_dir)
        if not done:
            print("已取消手眼标定。")
            return False
        if len(samples) < 6:
            print(f"至少需要 6 个样本，当前 {len(samples)} 个，请继续补充不同姿态。")
            continue
        try:
            candidate, distance, angle = qr_tool.compute_handeye(config, samples, config_path)
        except ValueError as exc:
            print("手眼解算失败：", exc)
            print("请改变机械臂姿态（绕至少两个不同轴旋转）后重新采集。")
            continue
        print("手眼标定完成，T_flange_camera =", candidate.tolist())
        print(f"样本一致性：{distance * 1000:.1f} mm / {angle:.2f} deg")
        return True


def calibrate_grasp(bench, config, config_path, payload):
    can = config["cans"][payload]
    save_dir = (ROOT / "dataset" / "qr_observations"
                / ("teach_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
    save_dir.mkdir(parents=True, exist_ok=True)
    print("请用拨杆把夹爪移动到正确抓取位置：夹爪指尖对准罐子两侧孔位，")
    print("夹爪闭合方向与二维码 X 轴平行，并沿二维码 Z 轴正对罐心。")
    samples, done = capture_loop(bench, payload, save_dir, single=True)
    if not done or not samples:
        print("已取消抓取示教。")
        return False
    observation = samples[0]
    tcp_pose = tcp_pose_from_sdk(config, bench.robot.get_current_pose())
    can["T_center_tcp"] = teach_center_tcp(config, payload, observation, tcp_pose).tolist()
    can["T_marker_tcp"] = None
    can["calibrated"] = True
    can.setdefault("approach_offset_tcp_m", [0.0, 0.0, -0.08])
    config["calibration_version"] = "qr_" + datetime.now().strftime("%Y%m%d_%H%M%S")
    try:
        plan = plan_grasp(config, observation["detection"], observation["robot_pose"])
        print("抓取位姿校验通过：")
        print("  grasp_pose    =", np.round(plan["grasp_pose"], 4).tolist())
        print("  pre_grasp_pose=", np.round(plan["pre_grasp_pose"], 4).tolist())
    except ValueError as exc:
        print("抓取位姿校验未通过：", exc)
        print("请检查示教姿态是否沿二维码 Z 轴正对罐心、夹爪闭合方向与二维码 X 轴平行。")
    save_config(config_path, config)
    print("抓取偏移已写入：", config_path)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(DEFAULT_LOCAL), help="标定输出文件（默认 config/qr_grasp.local.json）")
    parser.add_argument("--payload", default=None, help="标定的罐型，默认取 grasp_runtime.target_id")
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    if not config_path.exists():
        if config_path == DEFAULT_LOCAL:
            shutil.copyfile(DEFAULT_QR_CONFIG, config_path)
            print(f"未找到 {config_path}，已从出厂标定 {DEFAULT_QR_CONFIG.name} 复制作为起点。")
        else:
            raise SystemExit(f"配置文件不存在：{config_path}")

    config = load_config(config_path)
    payload = args.payload or config.get("grasp_runtime", {}).get("target_id", "CAN_A")
    if payload not in config["cans"]:
        raise SystemExit(f"未知罐型 {payload}，可选：{', '.join(config['cans'])}")

    print("=" * 60)
    print("二维码标定向导（全程不会自动移动机械臂）")
    print(f"标定文件：{config_path}")
    print(f"罐型：{payload}   坐标系：{config['robot_pose_frame']}   当前版本：{config.get('calibration_version')}")
    print("=" * 60)

    # 1. 码区边长
    current_mm = config["cans"][payload]["marker_size_m"] * 1000
    size_mm = ask_float("1) 用卡尺实测二维码黑色码区外边长（mm）", current_mm)
    set_marker_size(config, payload, size_mm)
    save_config(config_path, config)
    print(f"   码区边长已设为 {size_mm:.3f} mm（修改尺寸会作废旧的手眼标定）")

    # 2. 法兰 -> 夹爪闭合中心距离
    tcp_mm = float(np.asarray(config["T_flange_tcp"])[2][3] * 1000) if config.get("T_flange_tcp") else 0.0
    measured_mm = ask_float("2) 用直尺实测法兰面到夹爪闭合中心的距离（mm）", tcp_mm)
    apply_tcp_distance(config, measured_mm)
    save_config(config_path, config)
    print(f"   T_flange_tcp Z = {measured_mm:.2f} mm")

    bench = Bench(config)
    try:
        bench.open()
        print("\n3) 手眼标定：移动机械臂到二维码清晰可见的位置，")
        print("   至少采集 6 个姿态（建议 9 个），姿态要绕不同轴旋转、距离 0.3~0.6 m。")
        if not calibrate_handeye(bench, config, config_path, payload):
            print("手眼标定未完成，后续步骤跳过。")
            return
        config = load_config(config_path)
        bench.config = config
        bench.detector = QRPoseDetector(config["cans"], config.get("detector"))

        print("\n4) 抓取示教：把夹爪摆到正确抓取位后按 S 采集。")
        if not calibrate_grasp(bench, config, config_path, payload):
            return
    finally:
        bench.close()

    # 5. 开启抓取测试
    config = load_config(config_path)
    if ask_yes("5) 是否开启 motion.enabled 以便测试抓取？", False):
        config["motion"]["enabled"] = True
        save_config(config_path, config)
        print("   已开启 motion.enabled")
    else:
        print("   motion.enabled 保持关闭")

    print("\n标定完成。建议先用接近校验确认精度：")
    print("  把 grasp_runtime.stop_short_m 设为约 0.30，执行一次抓取任务，")
    print("  确认夹爪正对罐子后再改回 0.0。")
    print(f"标定文件：{config_path}")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已中断。")
    except (ValueError, OSError, KeyError, RuntimeError) as exc:
        raise SystemExit(f"标定失败：{exc}") from exc
