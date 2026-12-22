"""模拟 MQTT 前端测试界面（无需真实 broker）。

启动：
  python scripts/mqtt_test_app.py                # Mock 运行时（纯协议联调）
  python scripts/mqtt_test_app.py --hardware     # 真实硬件运行时（RealMan + 相机 + UDP 夹爪/灯光）
  python scripts/mqtt_test_app.py --broker-host 127.0.0.1   # 走真实 MQTT broker

浏览器打开 http://127.0.0.1:8765 即可。界面按 20261203 协议发布 down 报文，
回环 harness 复用 TargetRecognitionMqttService 的完整 _dispatch 流水线，
响应/事件/心跳作为 up 报文实时回显在报文日志中。

部署在域控、让客户终端只用浏览器访问（界面不与 run_mqtt_service 抢消息）：
  python scripts/mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0
  客户终端打开 http://<域控IP>:8765
"""
import argparse
import json
import os
import queue
import signal
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace
from typing import Any, Dict, List, Optional

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, ".pydeps_cam"))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from communication.protocol import MqttEnvelope  # noqa: E402


class MqttLog:
    """Ring buffer + SSE fan-out of all simulated MQTT traffic."""

    def __init__(self, size: int = 500) -> None:
        self._items: List[Dict[str, Any]] = []
        self._size = size
        self._subscribers: List[Any] = []
        self._lock = threading.Lock()

    def publish(self, direction: str, topic: str, payload_text: str) -> None:
        item = {
            "ts": time.strftime("%H:%M:%S"),
            "dir": direction,
            "topic": topic,
            "payload": payload_text,
        }
        with self._lock:
            self._items.append(item)
            if len(self._items) > self._size:
                self._items = self._items[-self._size:]
            subscribers = list(self._subscribers)
        for queue in subscribers:
            try:
                queue.put_nowait(item)
            except Exception:
                pass

    def subscribe(self) -> Any:
        q: "queue.Queue" = queue.Queue()
        with self._lock:
            for item in self._items:
                q.put_nowait(item)
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: Any) -> None:
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def clear(self) -> None:
        with self._lock:
            self._items = []


class LoopbackClient:
    """替换 TargetRecognitionMqttService 的 paho client，实现 broker 回环。"""

    def __init__(self, on_publish) -> None:
        self._on_publish = on_publish

    def publish(self, topic, payload=None, qos=0, retain=False, **kwargs):
        self._on_publish(topic, payload, qos, retain)
        return SimpleNamespace(mid=0, rc=0)

    def subscribe(self, *args, **kwargs):
        return (0, 0)

    def unsubscribe(self, *args, **kwargs):
        return (0, None)

    def will_set(self, *args, **kwargs):
        return None

    def username_pw_set(self, *args, **kwargs):
        return None

    def connect(self, *args, **kwargs):
        return 0

    def disconnect(self, *args, **kwargs):
        return None

    def loop_start(self, *args, **kwargs):
        return None

    def loop_stop(self, *args, **kwargs):
        return None


class MqttTestHarness:
    """Either drives the service in-process (loopback), over a real broker,
    or — with ``client_only`` — acts as a pure frontend against an already
    running ``run_mqtt_service.py`` (no local runtime, no down/# consumer)."""

    def __init__(self, config: Dict[str, Any], hardware: bool, vision: str,
                 qr_config_path: Optional[str],
                 broker_host: Optional[str], broker_port: int, log: MqttLog,
                 client_only: bool = False) -> None:
        self.log = log
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.client_only = client_only
        self.module_id = config.get("module_id", "trm-001")
        self._status_cache: Dict[str, Any] = {}
        self._frontend = None
        self._stop = threading.Event()
        self._threads: List[threading.Thread] = []
        self._preview_lock = threading.Lock()
        self._preview_camera_failed = False
        config = dict(config)
        if broker_host:
            config["host"] = broker_host
            config["port"] = broker_port

        if client_only:
            # 纯前端：只收发 broker 报文，不创建 runtime/service，避免和
            # 域控上正在运行的 run_mqtt_service 争抢 down/# 或同 client_id 互踢。
            if not broker_host:
                raise SystemExit("--client-only 需要同时指定 --broker-host")
            from communication.protocol import TopicFactory

            self._topics = TopicFactory(
                module_id=self.module_id,
                base=config.get("topic_base", "xby/target_recognition/v1"),
            )
            self.service = None
            self.runtime = None
            return

        from config.config import MODE_CONFIG

        if hardware:
            if vision == "qr":
                # QRPreviewRuntime 与 run_mqtt_service --vision qr 使用同一
                # grasp_preview_app 管线（本地标定配置 + 调优参数）。
                # 优先使用本地标定文件；未提供时回落到 example（已含出厂标定）。
                from communication.qr_runtime import QRPreviewRuntime

                qr_path = qr_config_path or os.path.join(ROOT, "config", "qr_grasp.local.json")
                qr_config = None
                if os.path.exists(qr_path):
                    from utils.qr_grasp import load_config

                    qr_config = load_config(qr_path)
                runtime = QRPreviewRuntime(config_path=qr_path, qr_config=qr_config,
                                           mode_config=MODE_CONFIG)
            else:
                from communication.hardware_runtime import HardwareRecognitionRuntime

                runtime = HardwareRecognitionRuntime(mode_config=MODE_CONFIG)
        else:
            from communication.mock_runtime import MockRecognitionRuntime

            runtime = MockRecognitionRuntime(mode_config=MODE_CONFIG)

        from communication.mqtt_service import TargetRecognitionMqttService
        self.service = TargetRecognitionMqttService(config, runtime=runtime)
        self.runtime = self.service.runtime

        if broker_host:
            # Broker mode keeps the service's own paho client and on_message:
            # down traffic flows over the broker, the dedicated frontend client
            # below logs the up traffic.
            self._frontend = None
        else:
            self.service.client = LoopbackClient(self._on_loopback_publish)

        self.service._on_connect(self.service.client, None, {}, 0)

    def start(self) -> None:
        if self.client_only:
            import paho.mqtt.client as mqtt

            self._frontend = mqtt.Client(client_id=f"mqtt-test-ui-{uuid.uuid4().hex[:8]}")
            self._frontend.on_message = self._on_broker_message
            try:
                self._frontend.connect(self.broker_host, self.broker_port, keepalive=30)
            except Exception as exc:
                raise SystemExit(
                    f"无法连接 MQTT broker {self.broker_host}:{self.broker_port}: {exc}"
                )
            self._frontend.loop_start()
            self._frontend.subscribe(f"{self.topics.prefix}/up/#", qos=1)
            return

        if self.broker_host:
            def serve() -> None:
                try:
                    self.service.connect()
                    self.service.client.loop_start()
                    self.service.publish_status(retain=True)
                    while not self._stop.is_set():
                        if self._stop.wait(self.service.heartbeat_interval_s):
                            break
                        self.service.publish_heartbeat()
                except Exception as exc:
                    self.log.publish("alarm", "bridge", json.dumps({"error": str(exc)}))

            thread = threading.Thread(target=serve, name="mqtt-service", daemon=True)
            thread.start()
            self._threads.append(thread)

            import paho.mqtt.client as mqtt

            self._frontend = mqtt.Client(client_id=f"mqtt-test-ui-{uuid.uuid4().hex[:8]}")
            self._frontend.on_message = self._on_broker_message
            self._frontend.connect(self.broker_host, self.broker_port, keepalive=30)
            self._frontend.loop_start()
            self._frontend.subscribe(f"{self.service.topics.prefix}/up/#", qos=1)
        else:

            def heartbeat() -> None:
                while not self._stop.wait(self.service.heartbeat_interval_s):
                    try:
                        self.service.publish_heartbeat()
                        self.service.publish_status(retain=True)
                    except Exception:
                        pass

            thread = threading.Thread(target=heartbeat, name="loopback-heartbeat", daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self) -> None:
        self._stop.set()
        if self.service is not None:
            try:
                self.service.stop()
            except Exception:
                pass
            try:
                self.service.client.loop_stop()
                self.service.client.disconnect()
            except Exception:
                pass
        for thread in self._threads:
            if thread.is_alive():
                thread.join(timeout=1.0)
        if self._frontend is not None:
            try:
                self._frontend.loop_stop()
                self._frontend.disconnect()
            except Exception:
                pass
            self._frontend = None
        if self.runtime is not None and hasattr(self.runtime, "shutdown"):
            try:
                with self._preview_lock:
                    self.runtime.shutdown()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # up path
    # ------------------------------------------------------------------
    def _on_loopback_publish(self, topic: str, payload: Any, qos: int, retain: bool) -> None:
        text = payload.decode("utf-8") if isinstance(payload, (bytes, bytearray)) else str(payload)
        self.log.publish("up", topic, text)

    def _on_broker_message(self, client, userdata, msg) -> None:
        text = msg.payload.decode("utf-8", "replace")
        self.log.publish("up", msg.topic, text)
        if msg.topic.endswith("/up/status"):
            try:
                self._status_cache = json.loads(text).get("payload") or {}
            except ValueError:
                pass

    # ------------------------------------------------------------------
    # down path
    # ------------------------------------------------------------------
    def publish(self, topic: str, payload: Dict[str, Any], message_id: Optional[str] = None) -> None:
        envelope = MqttEnvelope(
            source="frontend",
            target="target_recognition",
            module_id=self.module_id,
            message_type="request",
            payload=payload,
        )
        if message_id:
            # UI-supplied id lets the page correlate the up response
            # (correlation_id) back to the button that sent the request.
            envelope.message_id = message_id
        text = envelope.to_json()
        self.log.publish("down", topic, text)
        if self.broker_host:
            self._frontend.publish(topic, text, qos=1)
        else:
            message = SimpleNamespace(topic=topic, payload=text.encode("utf-8"))
            self.service._on_message(self.service.client, None, message)

    def _placeholder_jpeg(self, message: str) -> bytes:
        import cv2
        import numpy as np

        image = np.zeros((270, 480, 3), np.uint8)
        image[:] = (34, 38, 46)
        cv2.putText(image, "PREVIEW UNAVAILABLE", (95, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (190, 200, 210), 1)
        cv2.putText(image, message[:60], (30, 170),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (140, 155, 175), 1)
        ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        return buf.tobytes() if ok else b""

    # ------------------------------------------------------------------
    # grasp initial pose (loaded from the QR parameter file; default is the
    # current arm pose captured by "保存当前为起始位")
    # ------------------------------------------------------------------
    def _pose_robot(self):
        runtime = self.runtime
        robot = getattr(runtime, "_robot", None)
        if robot is None or not getattr(runtime, "_robot_connected", False):
            return None
        return robot

    def initial_pose_get(self) -> Dict[str, Any]:
        if self.client_only:
            return {
                "saved": None,
                "current": None,
                "note": "client-only 模式：起始位保存/回位请通过运行服务的进程操作",
            }
        runtime = self.runtime
        saved = (getattr(runtime, "qr_config", {}) or {}).get("initial_pose")
        current = None
        robot = self._pose_robot()
        if robot is not None:
            try:
                current = robot.get_current_pose()
            except Exception:
                current = None
        return {"saved": saved, "current": current}

    def initial_pose_save(self) -> Dict[str, Any]:
        if self.client_only:
            return {"ok": False, "error": "client-only 模式不支持保存起始位"}
        runtime = self.runtime
        robot = self._pose_robot()
        if robot is None:
            return {"ok": False, "error": "robot not connected"}
        pose = robot.get_current_pose()
        if not pose:
            return {"ok": False, "error": "read current pose failed"}
        cfg = getattr(runtime, "qr_config", None)
        path = getattr(runtime, "qr_config_path", None)
        if cfg is None or path is None:
            return {"ok": False, "error": "runtime has no qr config file"}
        cfg["initial_pose"] = [float(v) for v in pose]
        from utils.qr_grasp import save_config

        save_config(path, cfg)
        return {"ok": True, "saved": cfg["initial_pose"]}

    def initial_pose_move(self) -> Dict[str, Any]:
        if self.client_only:
            return {"ok": False, "error": "client-only 模式不支持回起始位"}
        runtime = self.runtime
        robot = self._pose_robot()
        if robot is None:
            return {"ok": False, "error": "robot not connected"}
        pose = (getattr(runtime, "qr_config", {}) or {}).get("initial_pose")
        if not pose:
            return {"ok": False, "error": "no initial pose saved yet"}
        if not robot.movej_p(pose, v=20, r=0, block=1):
            return {"ok": False, "error": "movej_p rejected the pose"}
        return {"ok": True, "moved_to": pose}

    def preview_jpeg(self) -> bytes:
        """One camera snapshot with QR detection overlay, as JPEG bytes."""
        import cv2

        runtime = self.runtime
        frame = None
        info = ""
        try:
            camera = getattr(runtime, "_camera", None)
            if camera is None and hasattr(runtime, "_ensure_camera"):
                runtime._ensure_camera()
                camera = runtime._camera
            if camera is None:
                return self._placeholder_jpeg("mock runtime has no camera")
            if self._preview_camera_failed:
                return self._placeholder_jpeg("camera initialization failed earlier")
            with self._preview_lock:
                if not getattr(runtime, "_camera_ready", False):
                    try:
                        camera.init()
                        if hasattr(runtime, "_camera_ready"):
                            runtime._camera_ready = True
                    except Exception as exc:
                        self._preview_camera_failed = True
                        return self._placeholder_jpeg(f"camera init failed: {exc}")
                # Preview does not display the colorized depth image. Avoid
                # the extra full-frame colorizer pass on every HTTP request.
                color, depth, _ = camera.get_frames(include_colorized_depth=False)
            if color is None:
                return self._placeholder_jpeg("camera returned no frames")

            calibration = {}
            try:
                calibration = camera.get_color_calibration()
            except Exception:
                pass
            detections = []
            detector = getattr(runtime, "_detector", None)
            if detector is not None and hasattr(detector, "detect"):
                try:
                    detections = detector.detect(
                        color,
                        calibration.get("camera_matrix"),
                        calibration.get("distortion_coefficients"),
                        depth,
                        camera.get_depth_scale() if hasattr(camera, "get_depth_scale") else 0.001,
                    )
                except Exception:
                    detections = []
            camera_matrix = calibration.get("camera_matrix")
            if detections and hasattr(detector, "draw"):
                frame = detector.draw(color, detections, camera_matrix)
            else:
                frame = color
            info = f"{len(detections)} target(s)" if detections else "no QR target"
        except Exception as exc:
            info = str(exc)

        if frame is None:
            return self._placeholder_jpeg(info or "preview unavailable")
        # Detection stays at the camera resolution. Send a smaller preview
        # image so the browser and HTTP connection do not become the frame
        # rate bottleneck.
        max_preview_width = 960
        if frame.shape[1] > max_preview_width:
            preview_height = round(frame.shape[0] * max_preview_width / frame.shape[1])
            frame = cv2.resize(frame, (max_preview_width, preview_height), interpolation=cv2.INTER_AREA)
        try:
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        except Exception:
            return self._placeholder_jpeg("jpeg encode failed")
        return buf.tobytes() if ok else self._placeholder_jpeg("jpeg encode failed")

    @property
    def topics(self):
        if self.service is not None:
            return self.service.topics
        return self._topics

    def status(self) -> Dict[str, Any]:
        if self.client_only:
            return self._status_cache or {"system_state": "unknown", "operation_mode": None}
        try:
            return self.runtime.status()
        except Exception:
            return {}


PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>目标识别模块 MQTT 测试台</title>
<style>
:root{--bg:#0f141a;--card:#171f28;--card2:#1d2733;--line:#2a3644;--fg:#dbe4ee;--dim:#8296ab;
--accent:#3aa2ff;--ok:#3ecf8e;--warn:#ffab4a;--err:#ff6b6b;--down:#c792ea;--up:#89ddff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 "Segoe UI","Microsoft YaHei",sans-serif}
header{display:flex;align-items:center;gap:16px;padding:10px 20px;background:var(--card);border-bottom:1px solid var(--line);position:sticky;top:0;z-index:5}
header h1{font-size:16px;margin:0}
.chip{padding:3px 10px;border-radius:12px;background:var(--card2);border:1px solid var(--line);font-size:12px;color:var(--dim)}
.chip b{color:var(--fg)}
.badge{padding:2px 8px;border-radius:10px;font-size:12px}
#resp-bar{position:sticky;top:49px;z-index:4;padding:7px 20px;background:#131a22;border-bottom:1px solid var(--line);font-size:13px;min-height:30px;color:var(--dim)}
#resp-bar.ok{color:var(--ok)}
#resp-bar.err{color:var(--err);background:#221316}
main{display:grid;grid-template-columns:420px 1fr;gap:14px;padding:14px 20px;max-width:1500px;margin:0 auto}
section{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
section h2{font-size:14px;margin:0 0 10px;color:var(--accent);letter-spacing:1px}
.row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin-bottom:8px}
button{background:var(--card2);color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:6px 12px;cursor:pointer;font-size:13px}
button:hover{border-color:var(--accent)}
button.primary{background:transparent;border-color:#2a6db5;color:#9ecbff}
button.primary:hover{background:#16283a}
button.danger{background:transparent;border-color:#a33;color:#ff9c9c}
button.hold:active{background:#1c4a77}
button:disabled,input:disabled,select:disabled{opacity:.4;cursor:not-allowed}
#manual-section.manual-off{opacity:.72}
button.sending{background:#5b4a1e!important;border-color:var(--warn)!important;opacity:.75}
button.ok{background:#1e4636!important;border-color:var(--ok)!important}
button.err{background:#5b2323!important;border-color:var(--err)!important}
button.holding{background:#173a5e;border-color:var(--accent);color:#fff}
button.active{background:#1c4a77;border-color:var(--accent);color:#fff}
label{color:var(--dim);font-size:12px}
input,select,textarea{background:#101720;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:5px 8px;font-size:13px}
input[type=number]{width:72px}
textarea{width:100%;font-family:Consolas,monospace;resize:vertical}
#levers{display:grid;grid-template-columns:repeat(6,1fr);gap:6px;margin-bottom:8px}
.jogcol{display:flex;flex-direction:column;gap:4px;align-items:stretch}
.jogcol .name{text-align:center;color:var(--dim);font-size:12px}
#log{height:520px;overflow-y:auto;background:#0b0f14;border:1px solid var(--line);border-radius:8px;padding:8px;font:12px/1.45 Consolas,monospace}
.msg{margin-bottom:8px;border-left:3px solid var(--line);padding-left:8px}
.msg.down{border-color:var(--down)} .msg.up{border-color:var(--up)}
.msg.alarm{border-color:var(--err)} .msg .head{display:flex;gap:8px;color:var(--dim)}
.msg .dir-down{color:var(--down)} .msg .dir-up{color:var(--up)}
.msg pre{margin:2px 0 0;white-space:pre-wrap;word-break:break-all;color:var(--fg)}
#result{font:12px Consolas,monospace;background:#0b0f14;border:1px solid var(--line);border-radius:8px;padding:8px;max-height:180px;overflow:auto;white-space:pre-wrap;word-break:break-all}
.slider{width:180px}
table.kv{font-size:12px;color:var(--dim)}
table.kv td{padding:1px 6px}
.hint{color:var(--dim);font-size:12px;margin-top:6px}
</style>
</head>
<body>
<header>
  <h1>目标识别模块 · MQTT 模拟测试台</h1>
  <span class="chip">模块 <b id="module-id">-</b></span>
  <span class="chip">模式 <b id="mode">-</b></span>
  <span class="chip">状态 <b id="state">-</b></span>
  <span class="badge" id="conn" style="background:#553">离线</span>
</header>
<div id="resp-bar">（每次操作的响应结果会显示在这里）</div>
<main>
<div>
  <section>
    <h2>系统控制</h2>
    <div class="row">
      <button id="btn-init" class="primary">初始化</button>
      <button id="btn-start">启动</button>
      <button id="btn-stop">停止</button>
      <button id="btn-reset">复位</button>
      <button id="btn-estop" class="danger">急停</button>
    </div>
    <div class="row">
      <span>工作模式：</span>
      <button id="btn-auto">自动</button>
      <button id="btn-manual">手动</button>
      <span class="hint" id="mode-hint"></span>
    </div>
  </section>

  <section>
    <h2>视觉识别抓取（自动模式）</h2>
    <div class="row">
      <button data-task="recognize">识别</button>
      <button data-task="grasp" class="primary">抓取</button>
      <label>超时 <input type="number" id="task-timeout" value="60000" style="width:80px"> ms</label>
    </div>
    <div class="row"><label>task_id</label><input id="task-id" style="flex:1"></div>
    <div id="result">（任务结果显示区）</div>
    <h2 style="margin-top:12px">抓取起始位姿</h2>
    <div class="row">
      <button id="btn-pose-save">保存当前为起始位</button>
      <button id="btn-pose-move" class="primary">回到起始位</button>
      <span class="hint" id="init-pose-text"></span>
    </div>
  </section>

  <section id="manual-section">
    <h2>手动控制（手动模式）</h2>
    <div class="row">
      <label>速度 <span id="speed-val">10</span>%</label>
      <input type="range" id="speed" class="slider" min="1" max="30" value="10">
      <span class="hint">20Hz movej_fd 透传点动</span>
    </div>
    <div id="levers"></div>
    <div class="row">
      <button id="btn-jogstop">停止点动</button>
      <span class="hint">按住 ↑/↓ 发送 jog，松开自动回中停止</span>
    </div>
    <h2 style="margin-top:12px">关节目标（deg）</h2>
    <div class="row" id="joint-targets"></div>
    <div class="row">
      <button id="btn-movej" class="primary">movej 移动</button>
      <label><input type="checkbox" id="movej-block" checked>阻塞</label>
    </div>
    <h2 style="margin-top:12px">夹爪</h2>
    <div class="row">
      <button id="btn-gripper-open">张开夹爪</button>
      <button id="btn-gripper-close">闭合夹爪</button>
      <span id="gripper-state" class="hint"></span>
    </div>
    <h2 style="margin-top:12px">采样罐 sample_can</h2>
    <div class="row" id="sample-actions"></div>
    <h2 style="margin-top:12px">补光灯</h2>
    <div class="row">
      <button id="btn-light-on">开灯</button>
      <button id="btn-light-off">关灯</button>
      <span id="light-state" class="hint"></span>
    </div>
  </section>
</div>

<div>
  <section>
    <h2>识别画面预览</h2>
    <div class="row">
      <button id="btn-preview-toggle" class="primary">开启预览</button>
      <label>刷新 <select id="preview-fps"><option value="800">0.8s</option><option value="400" selected>0.4s</option><option value="200">0.2s</option></select></label>
      <span class="hint" id="preview-info">QR 识别画面（含检测框）</span>
    </div>
    <img id="preview" style="width:100%;border:1px solid var(--line);border-radius:8px;display:none;background:#000">
  </section>
  <section>
    <h2>MQTT 报文（<span class="dir-down">down 前端→模块</span> / <span class="dir-up">up 模块→前端</span>）</h2>
    <div class="row">
      <label><input type="checkbox" id="f-heartbeat"> 隐藏心跳</label>
      <label><input type="checkbox" id="f-status"> 隐藏状态</label>
      <button id="btn-clear">清空</button>
      <span class="hint" id="msg-count"></span>
    </div>
    <div id="log"></div>
    <h2 style="margin-top:12px">自定义发布</h2>
    <div class="row"><input id="raw-topic" style="flex:1" placeholder="topic（留空用默认 down topic）"></div>
    <textarea id="raw-payload" rows="4">{"command_id": "", "directions": ["increase","hold","hold","hold","hold","decrease"], "speed_percent": 10, "timeout_ms": 15000}</textarea>
    <div class="row" style="margin-top:6px">
      <select id="raw-preset">
        <option value="">— 选择报文模板 —</option>
        <option value="jog">12.1 拨杆点动</option>
        <option value="joint">手动关节目标</option>
        <option value="sample">12.2 采样罐</option>
        <option value="mode">模式切换</option>
        <option value="control">系统控制</option>
        <option value="grasp">抓取任务</option>
        <option value="status">状态查询</option>
      </select>
      <button id="btn-raw" class="primary">发布</button>
      <button id="btn-raw-bad">发布非法 JSON（测试告警）</button>
    </div>
  </section>
</div>
</main>
<script>
const $=id=>document.getElementById(id);
let state='idle', mode='auto', joints=[0,0,0,0,0,0], msgTotal=0;
// crypto.randomUUID 只在安全上下文（https / localhost）可用；用局域网 IP 打开
// 时必须回退到 getRandomValues，否则按钮生成 message_id 时抛错、请求发不出去。
function newId(){
  if(window.crypto&&typeof crypto.randomUUID==='function')return crypto.randomUUID();
  const b=new Uint8Array(16);
  if(window.crypto&&crypto.getRandomValues)crypto.getRandomValues(b);
  else for(let i=0;i<16;i++)b[i]=Math.floor(Math.random()*256);
  return Array.from(b,x=>x.toString(16).padStart(2,'0')).join('');
}
const DIRECTIONS=['increase','hold','decrease'];

function setConn(ok){ $('conn').textContent=ok?'SSE 已连接':'离线';
  $('conn').style.background=ok?'#1e4636':'#553'; $('conn').style.color=ok?'var(--ok)':'var(--warn)';}

async function api(path, body){
  const res=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},
    body:body?JSON.stringify(body):undefined});
  return res.json();
}
/* ---------- button state feedback ----------
   sending: 发出请求即变黄；响应按 correlation_id 回到对应按钮：
   ok 变绿 1.2s，err 变红 2.5s；切换型按钮另有 active 常亮态。 */
const pending={};   // message_id -> button element
function track(btn, messageId){
  if(!btn||!messageId)return;
  pending[messageId]=btn;
  btn.classList.remove('ok','err');
  btn.classList.add('sending');
  setTimeout(()=>btn.classList.remove('sending'),6000);
}
function flash(btn, cls, ms){
  if(!btn)return;
  btn.classList.remove('ok','err');
  btn.classList.add(cls);
  setTimeout(()=>btn.classList.remove(cls),ms);
}
function resolveEnvelope(env, topic, ts){
  const c=env.correlation_id;
  const p=env.payload||{};
  const ok=!((p.accepted===false)||(p.success===false)||(p.status==='failed'));
  if(!c)return false;
  if(pending[c]){const btn=pending[c];delete pending[c];
    flash(btn, ok?'ok':'err', ok?1200:2500);}
  showResponse(ok, topicLabel(topic)+' → '+(ok?'成功':'失败')+'：'+responseDetail(p), ts);
  return true;
}
function topicLabel(topic){
  if(topic.endsWith('/up/control/response'))return '系统控制';
  if(topic.endsWith('/up/mode/response'))return '模式切换';
  if(topic.endsWith('/up/manual/joint/jog/response'))return '点动控制';
  if(topic.endsWith('/up/manual/joint/response'))return '关节目标';
  if(topic.endsWith('/up/manual/gripper/response'))return '夹爪控制';
  if(topic.endsWith('/up/sample_can/response'))return '采样罐';
  if(topic.endsWith('/up/task/result'))return '任务';
  if(topic.endsWith('/up/event'))return '事件';
  if(topic.endsWith('/up/config/response'))return '灯光/配置';
  if(topic.endsWith('/up/alarm'))return '告警';
  return topic;
}
function responseDetail(p){
  const parts=[];
  if(p.code&&p.code!=='ok')parts.push(p.code);
  if(p.robot_result)parts.push(p.robot_result);
  if(p.gripper_result)parts.push(p.gripper_result);
  if(p.status&&p.status!=='completed')parts.push(p.status);
  if(p.failure_reason)parts.push(p.failure_reason);
  if(p.failure_reason===null&&p.status==='completed')parts.push('completed');
  if(p.message)parts.push(p.message);
  return parts.length?parts.join(' | '):'ok';
}
function showResponse(ok, text, ts){
  const bar=$('resp-bar');
  bar.textContent=`[${ts||new Date().toLocaleTimeString('zh-CN',{hour12:false})}] ${ok?'✅':'❌'} ${text}`;
  bar.className=ok?'ok':'err';
}
async function publish(topic,payload,btn){
  let messageId=null;
  if(btn){messageId=newId();track(btn,messageId);}
  const body={topic:topic,payload:payload};
  if(messageId)body.message_id=messageId;
  return api('/api/publish',body);
}

/* ---------- status ---------- */
function updateManualControls(){
  const manual=(mode==='manual');
  const sec=$('manual-section');
  if(sec){
    sec.classList.toggle('manual-off',!manual);
    sec.querySelectorAll('button,input,select').forEach(el=>{el.disabled=!manual;});
  }
  $('mode-hint').textContent=manual
    ?'手动：拨杆/关节目标/夹爪可用'
    :'自动：仅任务可用，手动控制已禁用';
}
function requireManual(btn){
  if(mode==='manual')return true;
  $('mode-hint').textContent='⚠ 需先切换到手动模式';
  flash(btn,'err',1200);
  return false;
}
function applyStatus(p){
  p=(p&&typeof p==='object')?p:{};
  if(p.system_state){state=p.system_state;$('state').textContent=state;}
  if(p.operation_mode){
    mode=p.operation_mode;$('mode').textContent=mode;
    $('btn-auto').classList.toggle('active',mode==='auto');
    $('btn-manual').classList.toggle('active',mode==='manual');
  }
  if(Array.isArray(p.current_joints)){
    joints=p.current_joints.map(v=>{const n=Number(v);return Number.isFinite(n)?n:0;});
    renderJointTargets();
  }
  if(p.devices&&p.devices.light){
    const on=!!p.devices.light.on;
    $('btn-light-on').classList.toggle('active',on);
    $('btn-light-off').classList.toggle('active',!on);
    $('light-state').textContent=on?'灯:开':'灯:关';}
  if(p.devices&&p.devices.gripper){
    const g=p.devices.gripper||{};
    const text=(g.online?'夹爪在线':'夹爪离线')
      +(g.last_action?' · '+g.last_action:'')
      +(g.fault?' · fault':'');
    if($('gripper-state'))$('gripper-state').textContent=text;
  }
  updateManualControls();
}
/* ---------- SSE ---------- */
function connect(){
  const es=new EventSource('/api/events');
  es.onopen=()=>setConn(true);
  es.onerror=()=>{setConn(false);setTimeout(connect,2000);};
  es.onmessage=e=>{
    const m=JSON.parse(e.data);
    if(m.kind==='log') addLog(m.item);
    if(m.kind==='status') applyStatus(m.payload);
  };
}
function addLog(item){
  if(item.topic.endsWith('/heartbeat')&&$('f-heartbeat').checked)return;
  if(item.topic.endsWith('/up/status')&&$('f-status').checked)return;
  msgTotal++;$('msg-count').textContent=msgTotal+' 条';
  const div=document.createElement('div');
  const cls=item.dir==='down'?'down':(item.dir==='alarm'?'alarm':'up');
  div.className='msg '+cls;
  let payloadText;
  try{payloadText=JSON.stringify(JSON.parse(item.payload),null,1);}catch(_){payloadText=item.payload;}
  const dirCls=item.dir==='down'?'dir-down':'dir-up';
  div.innerHTML=`<div class="head"><span>${item.ts}</span><span class="${dirCls}">${item.dir==='down'?'DOWN ▶':'◀ UP'}</span><span>${item.topic}</span></div><pre></pre>`;
  div.querySelector('pre').textContent=payloadText;
  const log=$('log');log.appendChild(div);
  while(log.children.length>500)log.removeChild(log.firstChild);
  log.scrollTop=log.scrollHeight;
  try{const env=JSON.parse(item.payload);
    resolveEnvelope(env,item.topic,item.ts);
    if(item.topic.endsWith('/up/alarm')&&env.payload){
      showResponse(false,'告警：'+(env.payload.fault_type||'')+' '+(env.payload.reason||env.payload.message||''),item.ts);
    }
    if(env.payload&&(env.payload.current_joints||env.payload.system_state))applyStatus(env.payload);
    if(env.payload&&env.payload.task_id&&env.message_type==='event'&&item.topic.endsWith('/task/result'))showResult(env.payload);
    if(env.payload&&env.payload.status&&!env.payload.task_id&&item.topic.endsWith('/task/progress'))showProgress(env.payload);
    if(item.topic.endsWith('/manual/joint/jog/response')&&(env.payload||{}).accepted===false){
      document.querySelectorAll('#levers button').forEach(b=>flash(b,'err',1500));
      $('mode-hint').textContent='⚠ 点动被拒绝：'+(env.payload.code||'');
    }
  }catch(_){}
}
function showResult(p){$('result').textContent=JSON.stringify(p,null,2);}
function showProgress(p){$('result').textContent=JSON.stringify(p,null,2);}

/* ---------- system ---------- */
function control(cmd,btn){return publish(topics.control_request,{command:cmd,parameters:{},timeout_ms:30000},btn);}
$('btn-init').onclick=e=>control('initialize',e.currentTarget);
$('btn-start').onclick=e=>control('start',e.currentTarget);
$('btn-stop').onclick=e=>control('stop',e.currentTarget);
$('btn-reset').onclick=e=>control('reset',e.currentTarget);
$('btn-estop').onclick=e=>control('emergency_stop',e.currentTarget);
$('btn-auto').onclick=e=>publish(topics.mode_set_request,{mode:'auto'},e.currentTarget);
$('btn-manual').onclick=e=>publish(topics.mode_set_request,{mode:'manual'},e.currentTarget);

/* ---------- automatic tasks ---------- */
$('task-id').value='task-'+newId().slice(0,8);
document.querySelectorAll('button[data-task]').forEach(b=>{
  b.onclick=e=>{
    const task=b.dataset.task;
    const taskId='task-'+newId().slice(0,8);
    $('task-id').value=taskId;
    const payload={task_id:taskId,task_type:task,target_id:null,target_types:['sample_can'],
      timeout_ms:parseInt($('task-timeout').value)||60000};
    if(task==='grasp')payload.grasp={approach_offset_m:0.15,lift_offset_m:0.20,speed_percent:30};
    const topic=task==='recognize'?topics.recognize_request:topics.grasp_request;
    publish(topic,payload,e.currentTarget);
  };
});

/* ---------- manual jog levers ---------- */
const levers=$('levers');
for(let i=0;i<6;i++){
  const col=document.createElement('div');col.className='jogcol';
  col.innerHTML=`<span class="name">J${i+1}</span>
    <button class="hold" data-i="${i}" data-d="increase">↑</button>
    <button class="hold" data-i="${i}" data-d="decrease">↓</button>`;
  levers.appendChild(col);
}
let jogTimer=null;
function sendJog(directions){
  const payload={command_id:'cmd-jog-'+newId().slice(0,8),
    directions:directions,speed_percent:parseInt($('speed').value),timeout_ms:15000};
  publish(topics.manual_jog_request,payload);
}
function holdDirections(i,d){return Array.from({length:6},(_,k)=>k===i?d:'hold');}
document.querySelectorAll('#levers button').forEach(b=>{
  const i=+b.dataset.i, d=b.dataset.d;
  const start=e=>{e.preventDefault();
    if(mode!=='manual'){$('mode-hint').textContent='⚠ 需先切换到手动模式';return;}
    b.classList.add('holding');
    sendJog(holdDirections(i,d));
    if(jogTimer)clearInterval(jogTimer);
    jogTimer=setInterval(()=>sendJog(holdDirections(i,d)),400);
  };
  const stop=()=>{b.classList.remove('holding');
    if(jogTimer){clearInterval(jogTimer);jogTimer=null;}sendJog(Array(6).fill('hold'));};
  b.addEventListener('pointerdown',start);
  b.addEventListener('pointerup',stop);
  b.addEventListener('pointerleave',stop);
});
$('btn-jogstop').onclick=()=>{if(jogTimer){clearInterval(jogTimer);jogTimer=null;}
  document.querySelectorAll('#levers button').forEach(b=>b.classList.remove('holding'));
  sendJog(Array(6).fill('hold'));};
$('speed').oninput=e=>$('speed-val').textContent=e.target.value;

/* ---------- joint targets ---------- */
function renderJointTargets(){
  const box=$('joint-targets');
  const vals=Array.isArray(joints)?joints:[];
  const valueAt=i=>{const n=Number(vals[i]);return Number.isFinite(n)?n:0;};
  if(box.children.length===0){
    for(let i=0;i<6;i++){const inp=document.createElement('input');
      inp.type='number';inp.step='0.5';inp.id='jt'+i;inp.value=valueAt(i).toFixed(1);
      box.appendChild(inp);}
  } else {
    for(let i=0;i<6;i++)$('jt'+i).value=valueAt(i).toFixed(1);
  }
}
renderJointTargets();
updateManualControls();
$('btn-movej').onclick=e=>{
  if(!requireManual(e.currentTarget))return;
  const js=Array.from({length:6},(_,i)=>parseFloat($('jt'+i).value)||0);
  publish(topics.manual_joint_request,{command_id:'cmd-joint-'+newId().slice(0,8),
    joints:js,joint_unit:'deg',speed_percent:parseInt($('speed').value),
    blend_radius_percent:0,block:$('movej-block').checked,timeout_ms:30000},e.currentTarget);
};

/* ---------- sample_can ---------- */
const ACTIONS=[['motor1_extend','电机1伸出 1s'],['motor2_extend','电机2伸出 1.5s'],['unlock','解锁 2s'],
  ['motor1_retract','电机1缩回 2.5s'],['motor2_retract','电机2缩回 3s']];
const boxA=$('sample-actions');
ACTIONS.forEach(([a,label])=>{const b=document.createElement('button');b.textContent=label;
  b.onclick=ev=>{
    if(!requireManual(ev.currentTarget))return;
    publish(topics.sample_can_request,{command_id:'cmd-sample-'+newId().slice(0,8),
      action:a,timeout_ms:15000},ev.currentTarget);
  };
  boxA.appendChild(b);});

/* ---------- gripper ---------- */
$('btn-gripper-open').onclick=e=>{
  if(!requireManual(e.currentTarget))return;
  publish(topics.manual_gripper_request,{action:'open'},e.currentTarget);
};
$('btn-gripper-close').onclick=e=>{
  if(!requireManual(e.currentTarget))return;
  publish(topics.manual_gripper_request,{action:'close'},e.currentTarget);
};

/* ---------- light ---------- */
$('btn-light-on').onclick=e=>{
  if(!requireManual(e.currentTarget))return;
  publish(topics.light_control,{on:true},e.currentTarget);
};
$('btn-light-off').onclick=e=>{
  if(!requireManual(e.currentTarget))return;
  publish(topics.light_control,{on:false},e.currentTarget);
};
updateManualControls();

/* ---------- raw publish ---------- */
const PRESETS={
  jog:{topic:'down/manual/joint/jog/request',payload:{command_id:'',directions:['increase','hold','hold','hold','hold','decrease'],speed_percent:10,timeout_ms:15000}},
  joint:{topic:'down/manual/joint/request',payload:{joints:[0,0,90,0,90,0],joint_unit:'deg',speed_percent:10,blend_radius_percent:0,block:true,timeout_ms:30000}},
  sample:{topic:'down/sample_can/request',payload:{command_id:'',action:'motor1_extend',timeout_ms:15000}},
  mode:{topic:'down/mode/set',payload:{mode:'manual'}},
  control:{topic:'down/control/request',payload:{command:'initialize',parameters:{},timeout_ms:30000}},
  grasp:{topic:'down/task/grasp/request',payload:{task_id:'',task_type:'grasp',target_type:'sample_can',strategy:'auto',timeout_ms:60000}},
  status:{topic:'down/status/get',payload:{}}
};
$('raw-preset').onchange=e=>{const p=PRESETS[e.target.value];
  if(p){$('raw-topic').value=p.topic;$('raw-payload').value=JSON.stringify(p.payload,null,2);}};
$('btn-raw').onclick=()=>{
  let payload;
  try{payload=JSON.parse($('raw-payload').value);}catch(err){alert('JSON 解析失败：'+err.message);return;}
  const t=$('raw-topic').value||topics.manual_jog_request;
  publish(t,payload);
};
$('btn-raw-bad').onclick=()=>{
  fetch('/api/publish',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({topic:topics.manual_jog_request,payload:null,raw:'{bad json!'})});
};
$('btn-clear').onclick=async()=>{$('log').innerHTML='';msgTotal=0;$('msg-count').textContent='';await api('/api/clear');};

/* ---------- grasp initial pose ---------- */
async function loadInitialPose(){
  try{
    const d=await fetch('/api/initial_pose').then(r=>r.json());
    const p=d.saved;
    $('init-pose-text').textContent=d.note||(p
      ?'已保存（参数文件）: ['+p.map(v=>(+v).toFixed(3)).join(', ')+']'
      :'未保存：点「保存当前为起始位」把当前姿态写入参数文件');
  }catch(_){$('init-pose-text').textContent='';}
}
$('btn-pose-save').onclick=async()=>{
  const r=await api('/api/initial_pose',{action:'save'});
  showResponse(r.ok,r.ok?'起始位姿已保存到参数文件':'保存失败：'+(r.error||''),null);
  loadInitialPose();
};
$('btn-pose-move').onclick=async e=>{
  const btn=e.currentTarget;
  btn.classList.add('sending');
  const r=await api('/api/initial_pose',{action:'move'});
  btn.classList.remove('sending');
  showResponse(r.ok,r.ok?'机械臂已回到起始位姿':'回起始位失败：'+(r.error||''),null);
  flash(btn,r.ok?'ok':'err',r.ok?1500:2500);
};
loadInitialPose();

/* ---------- preview ---------- */
let previewTimer=null, previewRunning=false, previewURL=null, previewRequestActive=false;
$('btn-preview-toggle').onclick=()=>{
  if(previewTimer){clearInterval(previewTimer);previewTimer=null;
    $('preview').style.display='none';$('preview-info').textContent='QR 识别画面（含检测框）';
    $('btn-preview-toggle').textContent='开启预览';
    $('btn-preview-toggle').classList.remove('active');
    return;}
  $('preview').style.display='block';$('btn-preview-toggle').textContent='关闭预览';
  $('btn-preview-toggle').classList.add('active');
  const tick=()=>{
    // Do not start another camera request while the previous one is still
    // being encoded or transferred. Overlapping requests make the browser
    // show stale frames and cause the ThreadingHTTPServer queue to grow.
    if(previewRequestActive)return;
    if(state==='running'){$('preview-info').textContent='任务执行中，预览暂停…结束后自动恢复';return;}
    if(state==='fault'){$('preview-info').textContent='系统 fault，预览暂停';return;}
    previewRequestActive=true;
    // fetch→blob：部分浏览器内核拦截 img.src 直连加载，blob 方式全兼容
    fetch('/api/preview?t='+Date.now())
      .then(r=>{if(!r.ok)throw new Error('http '+r.status);return r.blob();})
      .then(b=>{
        if(previewURL)URL.revokeObjectURL(previewURL);
        previewURL=URL.createObjectURL(b);
        $('preview').src=previewURL;
      })
      .catch(()=>{$('preview-info').textContent='预览不可用（client-only 模式或相机未连接）';})
      .finally(()=>{previewRequestActive=false;});
  };
  tick();
  const start=()=>{if(previewTimer)clearInterval(previewTimer);
    previewTimer=setInterval(tick,parseInt($('preview-fps').value));};
  $('preview-fps').onchange=start;start();
};
$('preview').onerror=()=>{$('preview-info').textContent='预览失败：相机未就绪（先初始化）或任务执行中';};
$('preview').onload=()=>{$('preview-info').textContent='';};

/* ---------- boot ---------- */
fetch('/api/health').then(r=>r.json()).then(d=>{
  $('module-id').textContent=d.module_id;
  window.topics=d.topics;
  applyStatus(d.status);
  connect();
});
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    log: MqttLog = None  # type: ignore
    harness: MqttTestHarness = None  # type: ignore

    def log_message(self, *args) -> None:  # silence default access log
        pass

    def _send_json(self, obj: Any, code: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        # Strip the query string so /api/preview?t=... still routes correctly.
        path = self.path.split("?", 1)[0]
        if path == "/" or path.startswith("/index"):
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            # 避免浏览器缓存旧页面导致按钮行为与后端不一致
            self.send_header("Cache-Control", "no-store, must-revalidate")
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/initial_pose":
            self._send_json(self.harness.initial_pose_get())
        elif path == "/api/preview":
            if self.harness.client_only:
                self._send_json({"error": "client-only 模式无相机预览"}, 503)
                return
            data = self.harness.preview_jpeg()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        elif path == "/api/health":
            topics = self.harness.topics
            self._send_json({
                "module_id": self.harness.module_id,
                "status": self.harness.status(),
                "topics": {
                    "control_request": topics.control_request,
                    "mode_set_request": topics.mode_set_request,
                    "manual_joint_request": topics.manual_joint_request,
                    "manual_jog_request": topics.manual_jog_request,
                    "manual_gripper_request": topics.manual_gripper_request,
                    "sample_can_request": topics.sample_can_request,
                    "grasp_request": topics.grasp_request,
                    "light_control": topics.light_control,
                },
            })
        elif path == "/api/events":
            queue = self.log.subscribe()
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                # initial snapshot: last status
                self.wfile.write(
                    b"data: "
                    + json.dumps({"kind": "status", "payload": self.harness.status()}, ensure_ascii=False).encode("utf-8")
                    + b"\n\n"
                )
                self.wfile.flush()
                while True:
                    try:
                        item = queue.get(timeout=10)
                    except Exception:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                        continue
                    data = json.dumps({"kind": "log", "item": item}, ensure_ascii=False)
                    self.wfile.write(("data: " + data + "\n\n").encode("utf-8"))
                    # up/status 同时推一条 status 事件，页面顶栏状态才能实时刷新
                    # （client-only 模式下状态完全来自已运行服务的 retained 报文）。
                    if item.get("dir") == "up" and item.get("topic", "").endswith("/up/status"):
                        try:
                            payload = json.loads(item.get("payload") or "{}").get("payload")
                        except ValueError:
                            payload = None
                        if isinstance(payload, dict):
                            self.wfile.write(
                                ("data: " + json.dumps({"kind": "status", "payload": payload},
                                                       ensure_ascii=False) + "\n\n").encode("utf-8")
                            )
                    self.wfile.flush()
            except (ConnectionAbortedError, BrokenPipeError, OSError):
                pass
            finally:
                self.log.unsubscribe(queue)
        else:
            self._send_json({"error": "not found"}, 404)

    def do_POST(self) -> None:
        length = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(length).decode("utf-8") if length else "{}"
        try:
            body = json.loads(raw)
        except json.JSONDecodeError:
            self._send_json({"error": "invalid json body"}, 400)
            return
        if self.path == "/api/publish":
            topic = body.get("topic") or self.harness.topics.manual_jog_request
            if body.get("raw") is not None or body.get("payload") is None:
                # Deliberately broken payload: exercise the service alarm path.
                message = SimpleNamespace(topic=topic, payload=body.get("raw", "{bad").encode("utf-8"))
                self.harness.log.publish("down", topic, body.get("raw", "{bad"))
                if self.harness.broker_host:
                    self.harness._frontend.publish(topic, body.get("raw", "{bad"), qos=1)
                else:
                    self.harness.service._on_message(self.harness.service.client, None, message)
                self._send_json({"published": True, "topic": topic, "raw": True})
                return
            payload = body.get("payload")
            if not isinstance(payload, dict):
                self._send_json({"error": "payload must be a JSON object"}, 400)
                return
            message_id = body.get("message_id")
            if message_id is not None and not isinstance(message_id, str):
                self._send_json({"error": "message_id must be a string"}, 400)
                return
            self.harness.publish(topic, payload, message_id)
            self._send_json({"published": True, "topic": topic})
        elif self.path == "/api/clear":
            self.log.clear()
            self._send_json({"cleared": True})
        elif self.path == "/api/initial_pose":
            action = body.get("action")
            if action == "save":
                self._send_json(self.harness.initial_pose_save())
            elif action == "move":
                self._send_json(self.harness.initial_pose_move())
            else:
                self._send_json({"ok": False, "error": "action must be save or move"}, 400)
        else:
            self._send_json({"error": "not found"}, 404)


def main() -> None:
    parser = argparse.ArgumentParser(description="模拟 MQTT 前端测试界面")
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--http-host", default="127.0.0.1",
                        help="HTTP 绑定地址；域控对外提供界面时用 0.0.0.0")
    parser.add_argument("--module-id", default=None, help="默认取 MQTT_CONFIG.module_id")
    parser.add_argument("--topic-base", default=None)
    parser.add_argument("--hardware", action="store_true", help="使用真实硬件运行时")
    parser.add_argument("--vision", choices=["qr", "model"], default="qr", help="真实硬件视觉后端")
    parser.add_argument("--qr-config", default=None,
                        help="QR 标定配置文件（默认 config/qr_grasp.local.json，与 grasp_preview_app 一致）")
    parser.add_argument("--broker-host", default=None, help="可选：连接真实 MQTT broker 而非回环")
    parser.add_argument("--broker-port", type=int, default=1883)
    parser.add_argument("--client-only", action="store_true",
                        help="纯前端模式：只收发 broker 报文，不启动本地 runtime/service（需 --broker-host）")
    args = parser.parse_args()

    from config.config import MQTT_CONFIG

    config = dict(MQTT_CONFIG)
    if args.module_id:
        config["module_id"] = args.module_id
    if args.topic_base:
        config["topic_base"] = args.topic_base

    log = MqttLog()
    harness = MqttTestHarness(config, args.hardware, args.vision, args.qr_config,
                              args.broker_host, args.broker_port, log,
                              client_only=args.client_only)
    harness.start()

    Handler.log = log
    Handler.harness = harness
    server = ThreadingHTTPServer((args.http_host, args.http_port), Handler)

    mode = "broker %s:%d" % (args.broker_host, args.broker_port) if args.broker_host else "回环（无需 broker）"
    if args.client_only:
        runtime = "纯前端（不启动本地 runtime）"
    else:
        runtime = "硬件运行时" if args.hardware else "Mock 运行时"
    print(f"MQTT 模拟测试台: http://127.0.0.1:{args.http_port}  [{mode}] [{runtime}]")
    if args.http_host not in ("127.0.0.1", "localhost"):
        print(f"局域网访问: http://<本机IP>:{args.http_port}  （绑定 {args.http_host}）")
    print("Ctrl+C 退出")

    def _handle_shutdown(signum, frame):
        raise KeyboardInterrupt

    for sig_name in ("SIGTERM", "SIGHUP"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            try:
                signal.signal(sig, _handle_shutdown)
            except (ValueError, OSError):
                pass
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        harness.stop()
        server.server_close()


if __name__ == "__main__":
    main()
