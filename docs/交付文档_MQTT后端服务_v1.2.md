# 目标识别模块 MQTT 后端服务交付文档

版本：V1.2  
日期：2026-12-20  
交付形态：独立后端服务（客户通过 MQTT 接口调用）  
服务入口：`scripts/run_mqtt_service.py`

> V1.2 更新（2026-12-20）：全部参数集中到 `config/system.json`；系统整体状态可按需从机械臂 / 相机 / 夹爪中配置必需设备。
> V1.2 补丁 3（2026-12-21）：控制帧 CAN ID 由 `0x204` 改为 `0x2A4`；补充域控（Ubuntu / Windows）网页调试入口的部署与客户终端访问说明（见 9.9）。  
> V1.2 补丁 2（2026-12-21）：**夹爪/灯光只保留 UDP2CAN 输出**——不占用 CAN 适配器，`0x2A4` 控制帧按《UDP2CAN 协议》封装为 13 字节报文发往网关（默认 `192.168.1.141:4001`）；`control_can`/`manual_control` 配置段、CAN 自检脚本全部移除；使用说明见 7.6。  
> V1.2 补丁 1（2026-12-21）：点动链路看门狗与幂等节流；新增二维码标定向导；夹爪/灯光新增 UDP 上报通道。  
> V1.1 更新（2026-12-20）：夹爪与灯光改为手动接口字节语义；手动关节绝对运动改为异步独立链路，支持从参数文件读取目标角。

---

## 1 交付概述

本服务是“目标识别模块”的后端运行时，作为独立进程部署在设备侧，通过 MQTT Broker 与客户前端软件通信。服务内部完成：

- 二维码目标识别（D435 眼在手上，彩色图 + 对齐深度，PnP 位姿估计）；
- 抓取位姿计算与机械臂运动规划（使用操作员验证过的 `grasp_preview_app` 管线）；
- RealMan 机械臂控制、夹爪/灯光 UDP2CAN 输出、采样罐动作输出；
- 运行控制、自动/手动模式切换、手动关节运动与摇杆点动、状态/心跳/报警、参数配置与光源控制。

客户前端只需实现 MQTT 客户端，按协议收发 JSON 报文，不需要了解内部相机、算法、机械臂 SDK。

### 1.1 通信拓扑

```text
客户前端软件 ──MQTT──> MQTT Broker <──MQTT── run_mqtt_service.py（本服务）
                                                     │
                                                     ├─ RealMan 机械臂（TCP，默认 192.168.1.18:8080）
                                                     ├─ Intel RealSense D435（USB，彩色 + 深度）
                                                     └─ UDP2CAN 网关（UDP 13 字节帧，夹爪 + 灯光）
```

### 1.2 重要说明：识别抓取管线已与 grasp_preview_app 统一

交付前检查发现，`run_mqtt_service.py --vision qr` 原先调用的 `QRRecognitionRuntime` 使用的是通用 `plan_grasp + movel` 管线，与 `scripts/grasp_preview_app.py`（操作员验证过的准确抓取管线）**不一致**。本次已修复：

- 新增 `QRPreviewRuntime`（`communication/qr_runtime.py`），其 `recognize` / `grasp` 直接调用 `grasp_preview_app.run_once`；
- `scripts/run_mqtt_service.py --runtime hardware --vision qr` 改用 `QRPreviewRuntime`；
- `scripts/mqtt_test_app.py --hardware` 也改用同一 `QRPreviewRuntime`，测试台与生产服务行为一致；
- 修复了测试台原先把 `recognize` 递归替换导致内部识别固定返回 `task_busy`、只能依赖缓存码位姿的问题。

两条管线的差异对照：

| 项目 | 旧 `QRRecognitionRuntime`（plan_grasp 管线） | 现行 `QRPreviewRuntime`（grasp_preview_app 管线） |
| --- | --- | --- |
| 识别 | 稳定帧 + 单帧结果选优 | 多轮×3 帧识别取中值，≥2 帧成功，离散度 >6 mm 拒绝运动 |
| 几何 | 依赖 `qr_grasp.local.json` 中 `T_center_tcp` 等标定字段 | 操作员给定固定几何：罐心=码 X 轴 -50 mm，法兰距罐心 172 mm，闭合轴修正 -10 mm，高度修正 -4.2 mm |
| 逆解 | 单次 IK | 多 seed + 折叠构型模板 + 历史成功解缓存，按最小关节移动量选解，J2 ≤ 99.5° 预检 |
| 运动 | `movel` 分段 | `movej` 关节小步走到悬停（每步 ≤8°，J2≤100°）→ `movej_p` 沿工具轴 10 mm 直线进入（速度 6%，位置误差 ≤6 mm，J2≤100°） |
| 识别缓存 | 无 | `dataset/qr_observations/qr_tag_cache.json`、`grasp_seed_cache.json` |
| 夹爪 | 抓取前开爪、到位后闭爪、提升 | 管线本身不动夹爪；MQTT 任务在上位/抓取到位成功后，若 UDP 夹爪通道已连接则上报闭爪 |

> 结论：客户现场抓取的几何精度与操作员在 `grasp_preview_app.py` 中验证的结果一致。抓取几何和速度常量位于 `scripts/grasp_preview_app.py` 顶部（第 38-70 行附近），修改后需重启服务生效，未经现场验证请勿改动。

### 1.3 V1.1 更新说明（2026-12-20）

#### 1.3.1 夹爪与灯光控制接口（V1.2 补丁 2 起仅 UDP2CAN）

按 `docs/机械臂手动接口需求V2.xlsx`「导航控制」页的字节语义，夹爪与灯光由同一帧 CAN 报文下发。V1.2 补丁 2 起不再直接使用 CAN 适配器（USBCANFD-200U、zlgcan、`python-can` 全部移除），而是按《UDP2CAN 协议》把这帧 CAN 报文封装成 13 字节定长报文，用 UDP 发给 UDP2CAN 网关，由网关转成 CAN 总线报文：

| 项目 | 内容 |
| --- | --- |
| 通道 | UDP：服务端 → UDP2CAN 网关（默认 `192.168.1.141:4001`） |
| 帧长度 | 固定 13 字节，大端；单个数据报可含 N × 13 字节 |
| Byte0 | 帧信息：`0x08` 标准帧 / `0x88` 扩展帧 |
| Byte1~4 | CAN ID（32 位大端），默认 `0x2A4` |
| Byte5（DATA0） | 夹爪：`0` 无效 / `1` 张开 / `2` 闭合 / `3` 停止 |
| Byte6（DATA1） | 灯光：`0` 关闭 / `1` 打开 |
| Byte7~12 | 预留，固定 0 |
| 发送时机 | 连接即上报、指令变化立即补发、默认 20 ms 周期重发、断开补发停止 |
| 反馈（可选） | `local_port` 非 0 时监听，解析网关回传的 `0x3B7` 帧（同 13 字节格式） |

开合行程时间由 `GRIPPER_CONFIG` 的 `open_duration_s` / `close_duration_s` 决定（默认各 1 s），到时自动补发 `stop`，避免电机堵转；协议本身无位置/限位反馈。灯光与夹爪共用同一帧，因此两者状态在同一报文里同时下发。完整报文格式、网关要求与联调步骤见 7.6。

#### 1.3.2 手动关节绝对运动改为异步独立链路

- `down/manual/joint/request` 在后台线程执行阻塞 `movej`，响应立即返回 `accepted`，完成/失败通过 `up/event` 的 `manual_motion_completed` 通知；
- 与摇杆点动彻底解耦：下发目标角会先停正在运行的点动；绝对运动执行中收到点动会立即中止该运动并交给拨杆接管；不再返回 `jog_busy`；
- 请求可省略 `joints`，此时目标角从 `config/system.json` 的 `manual_joint` 段读取，现场改文件即时生效，无需重启；
- `stop` / `pause` / `emergency_stop` / `reset` 都会中止进行中的绝对运动。

### 1.4 V1.2 更新说明（2026-12-20）

#### 1.4.1 全部参数集中到 `config/system.json`

- 原来分散在 `config/config.py` 的机械臂、相机、夹爪、CAN、MQTT、模式、手动、物体、抓取、标定、算法与训练参数，全部迁移到单一文件 `config/system.json`，按段组织；
- `config/config.py` 改为加载器，继续导出 `ROBOT_CONFIG`、`CAMERA_CONFIG` 等常量，各模块导入方式不变；
- 路径类字段写相对项目根目录的路径（如 `models/model_final.pth`），加载时自动展开为绝对路径，便于换机部署；
- 修改 `system.json` 后重启服务生效；`manual_joint` 段例外（每次请求重读，热生效）；
- `config/manual_joint_targets.json` 已删除，目标角并入 `system.json` 的 `manual_joint` 段；
- 二维码手眼标定仍保存在 `config/qr_grasp.local.json`（由标定流程生成/覆写），不并入主配置。

#### 1.4.2 系统整体状态可按设备配置

- 新增 `health` 段，`required_devices` 可选 `robot_arm` / `camera` / `gripper`；
- 列入清单的设备任一异常时，`up/status.system_state` 报 `fault`，并在 `health.required_ok` / `health.failed` 中体现；
- 未列入清单的设备异常只写入 `device_errors`，不影响整体状态（例如现场不接夹爪时仍可判定为就绪）；
- `control initialize` 的 `accepted` 按同一清单判定，避免"必需设备缺失但返回成功"的模糊状态。

#### 1.4.3 `qr_grasp.example.json` 同步出厂标定

- `config/qr_grasp.example.json` 已写入与 `config/qr_grasp.local.json` 相同的出厂标定参数（仅 `motion.enabled` 不同，example 为 `true`）；
- 客户用默认 `--qr-config` 启动即可直接测试识别与抓取，无需先做标定；
- 该标定与出厂硬件强绑定，客户更换相机安装/夹爪/二维码尺寸时需重新标定（见 4.3）。

#### 1.4.4 新增现场标定向导 `scripts/qr_calibrate.py`

- 串起「码区边长（卡尺）→ 法兰到夹爪距离（直尺）→ 手眼标定（6~9 个姿态）→ 抓取示教 → 开启 motion.enabled」；
- 全程只读取机械臂位姿，不发送运动指令，移动机械臂由客户用拨杆完成；
- 手眼解算复用原 `qr_tool` 的算法并自动校验样本一致性（>5 mm 或 >2° 提示重采）；
- 抓取示教完成后自动做一次 `plan_grasp` 位姿校验，失败时提示检查示教姿态。

#### 1.4.5 点动链路健壮性修复

针对现场“拨杆回中不停止 / 前端下发没反应”的日志分析结果（前端约 19 条/秒洪泛、`hold` 在回调线程 join、点动无失联保护）修复：

- `jog_controller.py`：`hold` 改为只置停止标志（不再 join），新增 `manual_jog_timeout_s` 看门狗（默认 1.5 s），超时/失败通过回调同步运行时状态；
- `hardware_runtime.py`：相同拨杆状态幂等返回（`duplicate: true`）、不重启线程，`service` 侧跳过重复的状态发布；
- `system.json`：`mode.manual_jog_timeout_s` 新增，可按现场前端发包频率调整。

#### 1.4.6 手动控制链路改为 UDP2CAN 输出（V1.2 补丁 2 起为唯一通道）

针对客户电脑无法使用 CAN 的场景，夹爪/灯光控制改为按《UDP2CAN 协议》输出（协议与使用说明见 7.6）：

- `communication/control_udp.py`：把 `0x2A4` 控制帧封装成 13 字节定长报文发往 UDP2CAN 网关（连接即上报、变化即补发、默认 20 ms 周期重发、断开补发停止、可解析 `0x3B7` 反馈）；
- `gripper/gripper.py`：`create_gripper()` 直接按 `control_udp.enabled` 创建 UDP2CAN 设备；
- `communication/hardware_runtime.py`：夹爪与灯光共用同一 UDP 设备，链路错误键为 `control_udp`；
- V1.2 补丁 2 起删除 `control_can.py`、`control_link.py`、`control_can`/`manual_control` 配置段与 CAN 自检脚本，夹爪/灯光只有 UDP2CAN 一条链路。

---

## 2 交付物清单

交付目录为 `lora_grasp/`，核心内容如下：

| 路径 | 说明 |
| --- | --- |
| `scripts/run_mqtt_service.py` | **正式启动入口**，生产环境必须带 `--runtime hardware` |
| `scripts/mqtt_test_app.py` | 内部联调测试台（网页 + 回环或真实 Broker），**不是客户生产入口** |
| `examples/mqtt_frontend_demo.py` | 命令行模拟前端，用于收发报文自测 |
| `communication/mqtt_service.py` | MQTT 服务：订阅 `down/#`，分发、响应、心跳、遗嘱 |
| `communication/protocol.py` | Topic 定义与统一消息封装（当前 `version = "0.4"`） |
| `communication/qr_runtime.py` | `QRRecognitionRuntime`（基础）与 `QRPreviewRuntime`（正式 MQTT 二维码运行时） |
| `communication/hardware_runtime.py` | 通用硬件运行时（相机/机械臂/夹爪/手动运动/点动/采样罐/状态） |
| `communication/mock_runtime.py` | 无硬件 Mock 运行时（`--runtime mock`） |
| `communication/manual_motion.py` | 模式切换、手动关节/点动校验 |
| `communication/module_config.py` | 运行期参数配置存储与校验 |
| `communication/sample_can.py` | 采样罐动作执行（机械臂工具端 24 V 脉冲） |
| `communication/control_udp.py` | 夹爪/灯光 UDP2CAN 输出：13 字节定长帧（`0x2A4`，DATA0 夹爪 / DATA1 灯光），连接即上报、变化即补发、20 ms 重发、断开补发停止、可解析 `0x3B7` 反馈 |
| `robot/`、`camera/`、`gripper/`、`vision/`、`utils/` | 设备封装、RealSense 相机、夹爪、二维码位姿检测、标定与几何工具 |
| `config/system.json` | 唯一参数文件：机械臂、相机、夹爪、UDP 上报、MQTT、模式、手动、健康判定、算法与训练参数 |
| `config/config.py` | 加载 `system.json` 并导出为模块常量（含相对路径展开） |
| `communication/health.py` | 按 `health.required_devices` 推导系统整体状态 |
| `config/qr_grasp.example.json` | 二维码配置（已含出厂标定与抓取参数，可直接用于测试；现场重标时复制为 `config/qr_grasp.local.json` 再改） |
| `scripts/grasp_preview_app.py` | 操作员验证的识别抓取管线（也是抓取几何常量所在处） |
| `scripts/qr_calibrate.py` | 现场标定向导（量尺寸 + 手眼 + 抓取示教，全程只读位姿不自动运动） |
| `scripts/auto_grasp.py` | 识别/逆解等基础函数 |
| `docs/MQTT接口通信协议_V0.3.md` | 模式切换、手动关节、配置、光源等基础协议（完整自包含版本） |
| `docs/MQTT接口通信协议（20261203新增）.pdf` | 摇杆点动（jog）与采样罐（sample_can）接口协议 |
| `docs/机械臂手动接口需求V2.xlsx` | 夹爪 / 灯光控制字节语义依据（实现为 UDP，见 7.6） |
| `docs/qr_grasp.md` | 二维码打印、手眼标定、抓取示教与验证说明 |
| `docs/目标识别模块集成开发技术协议V1.0_20261008.docx` | 甲方技术协议 |
| `requirements-qr.txt` | 二维码运行时最低依赖清单 |

---

## 3 运行环境要求

### 3.1 软件环境

| 项目 | 要求 |
| --- | --- |
| 操作系统 | Windows 10/11 或 Ubuntu 22.04（Jetson 平台按项目技术协议部署） |
| Python | 3.9 及以上（已安装的虚拟环境/编译器均可） |
| Python 依赖 | `pip install -r requirements-qr.txt`：numpy 1.26.4、opencv-python 4.9.0.80、pyrealsense2>=2.55,<3、zxing-cpp>=2.2,<3、paho-mqtt==1.6.1、Robotic_Arm |
| 网络 | 服务主机与 UDP2CAN 网关 UDP 可达（夹爪/灯光 13 字节帧，见 7.6）；无需 CAN 适配器与 zlgcan 驱动 |
| MQTT Broker | 外部独立部署（如 Mosquitto / EMQX），默认监听 `127.0.0.1:1883` |
| 可选 | `.pydeps_cam` 本地依赖目录（若现场 Python 环境依赖安装在该目录，启动时需将其加入搜索路径） |

### 3.2 硬件连接

| 设备 | 连接 | 默认配置位置 |
| --- | --- | --- |
| RealMan 机械臂 | 网口，服务主动连接 | `config/config.py` → `ROBOT_CONFIG`：`host=192.168.1.18`、`port=8080` |
| Intel RealSense D435 | USB 3.0，彩色 + 深度 | 二维码管线使用 `qr_grasp.local.json` 的 `camera.color_size`（默认 1280×720）；模型管线使用 `config.py` 的 `CAMERA_CONFIG`（848×480，彩色 30 fps、深度 90 fps） |
| 夹爪与灯光 | UDP2CAN 网关，网口 UDP（默认 `192.168.1.141:4001`） | `config.py` → `CONTROL_UDP_CONFIG`（`enabled=true`、`host`、`port`、`control_id=0x2A4`、`feedback_id=0x3B7`、`send_period_s`，见 7.6） |
| 采样罐执行机构 | 机械臂工具端 24 V 输出 | `config.py` → `SAMPLE_CAN_CONFIG`（`voltage_type=3`，关断 `0`） |
| 光源 | 可选（默认未接） | 与夹爪共用 `CONTROL_UDP_CONFIG`，走报文里的 `light` 字段 |

> 注意：同一时间只能有一个进程占用 D435。运行本服务前，必须关闭 `main.py`、`preview_camera.py`、`grasp_preview_app.py` 等占用相机的程序。

---

## 4 部署与配置

### 4.1 安装依赖

```powershell
cd lora_grasp
pip install -r requirements-qr.txt
```

### 4.2 配置设备参数（`config/system.json`）

V1.2 起所有可配置参数集中在 `config/system.json`，`config/config.py` 只负责加载并导出为 `ROBOT_CONFIG` 等常量。路径类字段（键名以 `_path`/`_dir`/`_file` 结尾）写相对项目根目录的路径，加载时自动展开。

按现场修改：

1. `ROBOT_CONFIG`：机械臂 IP、端口，默认 `192.168.1.18:8080`。
2. `MQTT_CONFIG`：
   - `host` / `port`：Broker 地址（可用命令行 `--host` `--port` 覆盖）；
   - `module_id`：默认 `trm-001`（可用 `--module-id` 覆盖）；
   - `topic_base`：默认 `xby/target_recognition/v1`；
   - `username` / `password`：Broker 启用认证时填写（当前命令行未暴露，需在本文件设置）；
   - `heartbeat_interval_s`：心跳周期，默认 2 秒。
3. `CONTROL_UDP_CONFIG`（`control_udp` 段）：UDP2CAN 网关地址 `host`、端口 `port`、本地反馈端口 `local_port`、周期 `send_period_s`、帧信息 `frame_info` 与 CAN ID `control_id`/`feedback_id`（见 7.6）；不使用夹爪/灯光时把 `enabled` 设为 `false`。
4. `SAMPLE_CAN_CONFIG`：采样罐动作电平类型与脉宽，默认 24 V 脉冲、各动作脉宽按 20261203 协议。
5. `MODE_CONFIG`：手动模式速度上限（默认 30%）、点动周期与角速度系数，以及点动失联看门狗 `manual_jog_timeout_s`（默认 1.5 s）。
6. `manual_joint` 段：手动关节绝对运动的目标角（度）、速度与 blend，请求不带 `joints` 时读取；每次请求重新读文件，改完立即生效。
7. `health` 段：`required_devices` 选择系统整体状态由哪些设备决定（`robot_arm` / `camera` / `gripper`，见 4.5）。

### 4.3 二维码标定（`config/qr_grasp.example.json` / `config/qr_grasp.local.json`）

`config/qr_grasp.example.json` 已同步出厂标定：`robot_pose_frame=flange`、`T_flange_camera`、`T_flange_tcp`、`CAN_A` 的 `T_marker_tcp` / `approach_distance_m`，且 `motion.enabled=true`，客户启动服务即可直接测试识别与抓取（`--qr-config` 默认指向该文件）。注意：

1. 这套标定与出厂设备的相机安装位姿、法兰到夹爪中心距离、二维码打印尺寸绑定，客户硬件与之不一致时必须重新标定；
2. 首次上机建议先把 `grasp_runtime.stop_short_m` 设为约 `0.30`，确认夹爪正对罐子后再改回 `0.0`；
3. `CAN_B` 仍未标定（`calibrated=false`、`T_marker_tcp=null`），只有 `CAN_A` 可抓。

需要重新标定时，推荐直接运行向导（全程只读位姿，不自动运动，需要客户手动量尺寸并拨杆摆姿态）：

```powershell
python scripts\qr_calibrate.py --config config\qr_grasp.local.json --payload CAN_A
```

向导依次采集：码区边长（卡尺）→ 法兰到夹爪距离（直尺）→ 手眼标定（6~9 个姿态，自动校验一致性）→ 抓取示教（夹爪对准罐心）→ 是否开启 `motion.enabled`，并自动完成抓取位姿校验。原有分步命令仍保留，需要手工操作时按 `docs/qr_grasp.md` 复制模板后逐步执行：

```powershell
Copy-Item config/qr_grasp.example.json config/qr_grasp.local.json
```

然后完成二维码打印与实测尺寸、`T_flange_camera` 手眼标定、`T_flange_tcp` / `T_sdk_tcp`、`calibration_version`、罐型尺寸 `marker_size_m`、两罐型 `CAN_A` / `CAN_B` 配置。`config/qr_grasp.local.json` 在 `.gitignore` 中（本地实测文件默认不提交）。
3. 抓取几何与速度不在 JSON 中，而在 `scripts/grasp_preview_app.py` 顶部常量，现场已验证值出厂即固化；仅在重新验证后修改。
4. 必须保证服务进程对 `dataset/qr_observations/` 目录可写，用于保存识别缓存和 IK 种子缓存。若现场移动过罐子/改变了工位，需删除旧的 `qr_tag_cache.json` 或重新示教识别，避免旧缓存误导。

### 4.4 参数配置接口可调项

前端可通过 `down/config/get` / `down/config/set` 调整的键（见 `communication/module_config.py`）：识别置信度、搜索策略、抓取偏移/速度、任务默认超时 `task.default_timeout_ms`、光源最大亮度等。相机/标定/机械臂底层参数不向前端开放。手动关节目标角不走 MQTT 配置，而是 `config/system.json` 的 `manual_joint` 段（见 7.5）。

### 4.5 系统状态判定（`health` 段）

```json
"health": {
  "required_devices": ["robot_arm", "camera"]
}
```

- `required_devices` 可选值：`robot_arm`、`camera`、`gripper`，任一未知名称会被忽略；
- 列入清单的设备任一异常：`up/status.system_state` 报 `fault`，`health.required_ok=false`，`health.failed` 列出失败设备；
- 未列入清单的设备异常只写入 `device_errors`，不影响整体状态（例如夹爪不接时可只要求机械臂与相机）；
- `control initialize` 的 `accepted` 同样按该清单判定：全部必需设备就绪才返回 `accepted=true` 并进入 `idle`，否则进入 `fault`；
- 修改后需重启服务生效（`manual_joint` 段除外）。

---

## 5 启动与停止

### 5.1 先启动 Broker

本服务不启动 Broker。客户环境需先准备好 MQTT Broker（例如本机 1883 端口）。Broker 未启动或地址错误时，服务在启动阶段连接失败并退出，需由外部守护程序负责拉起或人工重启。

### 5.2 正式启动（生产环境）

```powershell
cd lora_grasp
python scripts/run_mqtt_service.py ^
  --runtime hardware ^
  --vision qr ^
  --qr-config config/qr_grasp.local.json ^
  --host 127.0.0.1 ^
  --port 1883 ^
  --module-id trm-001 ^
  --log-level INFO
```

参数说明：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `--runtime` | `mock` | **生产必须传 `hardware`**；`mock` 仅用于无硬件协议联调 |
| `--vision` | `qr` | 二维码管线（推荐，正式交付）；`model` 为原模型检测管线（需 Detectron2/模型权重） |
| `--qr-config` | 示例文件 | **生产必须指向现场标定文件 `config/qr_grasp.local.json`** |
| `--host` / `--port` | `127.0.0.1` / `1883` | Broker 地址 |
| `--module-id` | `trm-001` | 模块编号，决定 Topic 前缀 |
| `--log-level` | `INFO` | 日志级别；抓取过程日志前缀 `[grasp_preview]` |

### 5.3 内部联调方式（可选）

```powershell
# 无硬件，验证协议报文回路
python scripts/run_mqtt_service.py --runtime mock

# 内部网页测试台（不是客户交付入口）
python scripts/mqtt_test_app.py                 # Mock 回环
python scripts/mqtt_test_app.py --hardware      # 真实硬件回环
python scripts/mqtt_test_app.py --broker-host 127.0.0.1
```

### 5.4 停止

在控制台 `Ctrl+C` 可正常退出：服务会先下发停止任务、断开设备（`runtime.shutdown()`）再退出。现场建议用进程管理器/计划任务保持常驻，并保留标准输出日志。

---

## 6 启动后操作顺序与自检

1. 服务启动后自动连接 Broker，订阅 `xby/target_recognition/v1/{module_id}/down/#`，并开始发布 `up/heartbeat`（默认 2 秒）和 retained 的 `up/status`。
2. 前端订阅 `up/#`，确认收到心跳。
3. 下发初始化：

```json
{
  "command": "initialize",
  "timeout_ms": 30000,
  "parameters": {}
}
```

检查 `up/control/response.payload.accepted == true`，再查 `up/status` 确认 `devices.robot_arm.online`、`devices.depth_camera.online` 等。初始化失败时 `accepted=false`、`code=init_failed`，并进入 `fault` 状态，需排查后重新初始化。
4. 确认模式为 `auto`（默认）。若当前为 `manual`，先发 `down/mode/set` 切回 `auto`。
5. 下发识别任务验证二维码识别（`task_id` 自定，`target_id` 为码内容 `CAN_A` / `CAN_B`；不传则用配置默认目标）。
6. 确认现场标定和位姿后下发抓取任务。
7. 手动/运维接口按需使用：模式切换、手动关节（默认读取 `config/system.json` 的 `manual_joint` 段，也可在请求里带 `joints`）、摇杆点动、采样罐动作、配置查询、光源控制。手动关节的应答只表示已接受，完成结果看 `up/event` 的 `manual_motion_completed`。

自检示例命令（使用仓库自带模拟前端）：

```powershell
python examples/mqtt_frontend_demo.py --task initialize
python examples/mqtt_frontend_demo.py --task set_auto
python examples/mqtt_frontend_demo.py --task recognize --target-id CAN_A
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_A
```

---

## 7 MQTT 接口约定

### 7.1 通用消息封装

所有上下行 payload 均为 JSON，外层封装统一字段：`protocol`（固定 `xby.target_recognition.mqtt`）、`version`（当前代码为 `0.4`）、`message_id`、`correlation_id`、`timestamp`、`source`、`target`、`module_id`、`message_type`、`payload`。

### 7.2 Topic 清单

基础前缀：`xby/target_recognition/v1/{module_id}`

| 方向 | Topic | 用途 |
| --- | --- | --- |
| 前端→模块 | `down/control/request` | initialize/start/stop/pause/resume/reset/emergency_stop/set_mode |
| 模块→前端 | `up/control/response` | 控制响应 |
| 前端→模块 | `down/mode/set` | 自动/手动模式切换 |
| 模块→前端 | `up/mode/response` | 模式切换响应 |
| 前端→模块 | `down/manual/joint/request` | 手动关节绝对目标运动（可省略 `joints`，读取参数文件；异步执行） |
| 模块→前端 | `up/manual/joint/response` | 手动关节运动响应（`robot_result=accepted`，完成结果走 `up/event`） |
| 前端→模块 | `down/manual/joint/jog/request` | 摇杆拨杆连续点动（20261203） |
| 模块→前端 | `up/manual/joint/jog/response` | 点动响应（20261203） |
| 前端→模块 | `down/sample_can/request` | 采样罐动作（20261203） |
| 模块→前端 | `up/sample_can/response` | 采样罐动作响应（20261203） |
| 前端→模块 | `down/task/recognize/request` | 目标识别任务（二维码识别） |
| 前端→模块 | `down/task/grasp/request` | 抓取任务 |
| 前端→模块 | `down/task/control/request` | 任务停止/取消/暂停 |
| 模块→前端 | `up/task/progress` | 任务阶段进度 |
| 模块→前端 | `up/task/result` | 任务最终结果 |
| 前端→模块 | `down/status/get` | 状态查询 |
| 模块→前端 | `up/status` | 系统总体状态（retained） |
| 模块→前端 | `up/device/status` | 设备与算法状态 |
| 前端→模块 | `down/config/get` `down/config/set` | 参数查询/设置 |
| 模块→前端 | `up/config/response` | 参数与光源响应 |
| 前端→模块 | `down/light/control` | 光源控制 |
| 模块→前端 | `up/alarm` | 故障与报警 |
| 模块→前端 | `up/heartbeat` | 心跳（含遗嘱消息） |
| 模块→前端 | `up/event` | 普通事件（含 `manual_motion_completed` 手动关节运动完成/失败通知） |

字段级定义、错误码、示例报文见：

- `docs/MQTT接口通信协议_V0.3.md`（模式、手动关节、配置、光源、状态、报警、心跳等）
- `docs/MQTT接口通信协议（20261203新增）.pdf`（摇杆点动、采样罐）

### 7.3 二维码识别/抓取任务说明

识别任务请求关键字段：

```json
{
  "task_id": "task-20261218-0001",
  "task_type": "recognize",
  "target_id": "CAN_A",
  "timeout_ms": 30000
}
```

抓取任务请求关键字段：

```json
{
  "task_id": "task-20261218-0002",
  "task_type": "grasp",
  "target_id": "CAN_A",
  "timeout_ms": 60000
}
```

要点：

1. `target_id` 即二维码内容（如 `CAN_A`、`CAN_B`），必须存在于 `qr_grasp.local.json` 的 `cans` 中；不传时使用配置默认目标（默认 `CAN_A`）。传了不存在的值返回失败 `unknown_target_id: <值>`。
2. `task_id` 必须每次任务唯一。服务在异步执行模式下会缓存最近 100 个任务结果，重复的 `task_id` 不会重做抓取，而是返回 `duplicate_task_in_progress` 或缓存结果；重启缓存清空。
3. 自动任务在后台线程执行，抓取运动期间仍可处理 `stop` / `emergency_stop` / `status/get` 等消息。
4. 成功结果（二维码管线）关键字段：

```json
{
  "task_id": "task-20261218-0002",
  "task_type": "grasp",
  "status": "completed",
  "success": true,
  "duration_ms": 18500,
  "failure_reason": null,
  "recognition_result": {"detected": true, "pipeline": "grasp_preview_app"},
  "grasp_result": {"robot_result": "completed", "gripper_result": "closed"}
}
```

`gripper_result` 为 `closed` 表示 CAN 夹爪已执行闭爪指令，`not_closed` 表示未执行或夹爪未连接（此时仍可能已运动到位，需结合现场日志确认，不要假设已夹牢）。

5. 失败结果 `status=failed`，`failure_reason` 为具体原因（如 `qr_task_failed`、`qr_target_not_found`、`not_initialized`、`mode_mismatch`、`task_busy`、`system_not_ready`、`robot_motion_failed`、`joint_2_limit_exceeded` 等），`message` 附带最后几条流程日志，便于定位。
6. 抓取识别成功后会更新 `dataset/qr_observations/qr_tag_cache.json` 和 `grasp_seed_cache.json`，用于下一次快速识别与 IK 选解；它们属于运行缓存，不属于配置。
7. 识别/抓取的几何、速度、J2 限位等由 `scripts/grasp_preview_app.py` 常量决定；MQTT 请求中的 `grasp` 参数不覆盖该管线参数（与操作员验证流程保持一致）。

### 7.4 分类说明（不同 `task_type`）

当前二维码管线按请求路由：

- `down/task/recognize/request` 且 `task_type` 为 `recognize`（或省略）：只识别，不运动；
- `down/task/grasp/request` 且 `task_type` 不为 `recognize`：识别 + 抓取运动；若请求显式带 `task_type: "recognize"`，仍按仅识别处理。

### 7.5 手动关节绝对运动与摇杆点动（V1.1）

两条链路相互独立，可同时挂在同一客户端。

#### 7.5.1 绝对关节运动 `down/manual/joint/request`

请求（省略 `joints` 时读取 `config/system.json` 的 `manual_joint` 段）：

```json
{
  "joint_unit": "deg",
  "speed_percent": 10,
  "blend_radius_percent": 0,
  "timeout_ms": 30000
}
```

也可显式指定目标（优先于参数文件）：

```json
{"joints": [0, -20, 90, 0, 50, 0], "speed_percent": 10}
```

响应立即返回（不等运动结束）：

```json
{
  "accepted": true,
  "code": "ok",
  "robot_result": "accepted",
  "target_source": "file",
  "joints": [0, -20, 90, 0, 50, 0],
  "current_joints": [0, -20, 90, 0, 50, 0]
}
```

运动结束后在 `up/event` 发布完成通知：

```json
{
  "event": "manual_motion_completed",
  "status": "completed",
  "success": true,
  "robot_result": "completed",
  "current_joints": [...]
}
```

失败时 `status=failed`，`code` 为 `motion_failed`、`motion_preempted`（被新指令或点动接管）或 `motion_timeout`（`timeout_ms` 默认 30 s，超时会主动停机）。

参数文件格式（每次请求重新读取，改完即时生效）：

```json
{
  "target_joints_deg": [0, -20, 90, 0, 50, 0],
  "speed_percent": 10,
  "blend_radius_percent": 0
}
```

文件缺失或格式错误返回 `target_file_missing` / `target_file_invalid` / `target_file_error`，不会触发运动。

校验与边界：6 个关节、`speed_percent` 1~30、`joint_unit` 仅 `deg/rad`、`blend_radius_percent` 0~100；与 V1.0 相同，该接口不做关节限位与自碰撞规划。

#### 7.5.2 两条链路的关系

| 场景 | 行为 |
| --- | --- |
| 点动运行中收到绝对关节指令 | 先停点动，再执行目标角运动 |
| 绝对运动执行中收到点动 | 立即中止绝对运动（`rm_set_arm_stop`）并交给拨杆接管 |
| 绝对运动执行中再次收到绝对指令 | 最后一条优先，旧运动记为 `motion_preempted` |
| `stop` / `pause` / `emergency_stop` / `reset` | 中止绝对运动与点动 |

> 兼容性提示：`block` 字段仍可传但不再改变时序，完成判断请使用 `up/event` 的 `manual_motion_completed`。

#### 7.5.3 摇杆点动 `down/manual/joint/jog/request`

`directions` 固定 6 个，取值 `increase/hold/decrease`（对应 J1~J6）；收到非 `hold` 后服务端以 20 Hz 流式下发，全部 `hold` 即停止。speed=10 时约 2°/s、speed=30 时约 6°/s。响应发布到 `up/manual/joint/jog/response`。

点动链路的可靠性约定（V1.2 补丁）：

1. **看门狗**：服务端记录最后一条点动指令时间，超过 `mode.manual_jog_timeout_s`（默认 1.5 s）没有新指令即自动停流并把状态置回 `idle`，避免丢包/断线后机械臂一直走；
2. **幂等**：与上一条完全相同的 `directions` + `speed_percent` 只刷新看门狗，响应里带 `"duplicate": true`，不会重启点动线程、也不会重复发布 `up/status`；
3. **不阻塞回调**：`hold` 只置停止标志，不再在 MQTT 回调线程里 join 点动线程，急停/状态查询不会被慢速 `movej_canfd` 卡住；
4. **失败可见**：`movej_canfd` 被 SDK 拒绝或看门狗超时会写入 `last_error`/`last_stop_reason`（`jog_timeout`、`motion_failed`），状态回到 `idle`。

前端配合建议：拨杆只在状态变化时发送（间隔 ≥200 ms 即可维持看门狗）；重连/重订阅成功后先补发一次全 `hold`。

### 7.6 夹爪/灯光 UDP2CAN 输出（V1.2 补丁 2 起为唯一通道）

#### 7.6.1 适用场景与数据流

服务端不直接占用 CAN 适配器，而是把 `0x2A4` 手动控制帧按《UDP2CAN 协议》封装为 13 字节定长报文，用 UDP 发给 UDP2CAN 网关（默认 `192.168.1.141:4001`），由网关转成 CAN 帧驱动夹爪与灯光；因此现场不需要 zlgcan、`python-can` 或 USB-CAN 盒子。

```text
run_mqtt_service.py ──UDP(13B 定长)──> UDP2CAN 网关（192.168.1.141:4001）──CAN──> 夹爪/灯光
        ▲                                    │
        └─────────MQTT（客户前端）────────────┘   0x3B7 反馈可回传到 local_port
```

- 服务端只在连接、指令变化、周期重发（默认 20 ms，与原 CAN 控制帧一致）、断开时发送；
- 网关回传的 `0x3B7` 帧（同样 13 字节封装）在 `local_port` 非 0 时接收并解析，供 `Gripper.get_feedback()` 读取（含 `age_s`）。

#### 7.6.2 配置（`config/system.json` → `control_udp`）

```json
"control_udp": {
  "enabled": true,
  "host": "192.168.1.141",
  "port": 4001,
  "local_port": 0,
  "send_period_s": 0.02,
  "receive_timeout_s": 0.1,
  "frame_info": 8,
  "control_id": 676,
  "feedback_id": 951,
  "gripper_codes": {"none": 0, "open": 1, "close": 2, "stop": 3},
  "light_codes": {"off": 0, "on": 1}
}
```

| 配置项 | 默认 | 说明 |
| --- | --- | --- |
| `enabled` | `true` | UDP 通道总开关；`false` 时 `initialize` 不会连接，`devices.gripper/light.online=false`，`device_errors.control_udp` 给出原因 |
| `host` | `192.168.1.141` | UDP2CAN 网关 IP，必填 |
| `port` | `4001` | 网关接收端口（1~65535），必填 |
| `local_port` | `0` | 本地监听端口，接收网关回传的 `0x3B7` 反馈；`0` 表示不监听 |
| `send_period_s` | `0.02` | 周期重发间隔（0~5 s）；`0` 表示只在连接与指令变化时发送 |
| `receive_timeout_s` | `0.1` | 反馈接收超时（仅 `local_port` 非 0 时生效） |
| `frame_info` | `8`（`0x08`） | 帧信息：`0x08` 标准帧 / `0x88` 扩展帧 |
| `control_id` | `676`（`0x2A4`） | 控制帧 CAN ID；标准帧最大 `0x7FF`，扩展帧最大 `0x1FFFFFFF` |
| `feedback_id` | `951`（`0x3B7`） | 反馈帧 CAN ID |
| `gripper_codes` | `none/open/close/stop = 0/1/2/3` | 夹爪指令到 DATA0 数值的映射 |
| `light_codes` | `off/on = 0/1` | 灯光指令到 DATA1 数值的映射 |

改完 `system.json` 需重启服务生效（`manual_joint` 段除外）。

#### 7.6.3 报文格式（13 字节定长，大端）

每个 UDP 数据报是一个或多个 13 字节帧；服务端每帧只发一个：

| 字节 | 字段 | 取值 |
| --- | --- | --- |
| Byte0 | 帧信息 | `0x08` 标准数据帧（默认）/ `0x88` 扩展数据帧 |
| Byte1~4 | CAN ID | 32 位大端右对齐，默认 `00 00 02 A4`（`0x2A4`） |
| Byte5 `DATA[0]` | 夹爪 | `0` 无效 / `1` 张开 / `2` 闭合 / `3` 停止 |
| Byte6 `DATA[1]` | 灯光 | `0` 关闭 / `1` 打开 |
| Byte7~12 `DATA[2..7]` | 预留 | 固定 `0x00` |

示例（夹爪闭合、灯光打开）：

```text
08 00 00 02 A4 02 01 00 00 00 00 00 00
```

典型序列（`GRIPPER_CONFIG` 默认开合各 1 s）：

```text
08 00 00 02 A4 00 00 00 00 00 00 00 00   # 连接后首次上报（无效/关灯）
08 00 00 02 A4 01 00 00 00 00 00 00 00   # 张开
08 00 00 02 A4 03 00 00 00 00 00 00 00   # 1 s 后自动停止
08 00 00 02 A4 02 00 00 00 00 00 00 00   # 闭合
08 00 00 02 A4 03 00 00 00 00 00 00 00   # 1 s 后自动停止
08 00 00 02 A4 03 01 00 00 00 00 00 00   # 灯光打开
08 00 00 02 A4 03 00 00 00 00 00 00 00   # 灯光关闭
08 00 00 02 A4 03 00 00 00 00 00 00 00   # 断开服务时补发停止
```

#### 7.6.4 网关侧要求

1. **接收端口**：UDP2CAN 网关在 `192.168.1.141:4001` 接收 13 字节定长帧并原样转成 CAN 总线报文（标准帧 `0x2A4`）；
2. **执行夹爪**：`DATA[0]=1` 张开、`2` 闭合、`3` 立即停止电机、`0` 不动作。服务端在 `open_duration_s`/`close_duration_s` 后会补发 `3`，电机是否靠限位自停由机构决定；
3. **执行灯光**：`DATA[1]=1` 开、`0` 关；
4. **粘包兼容**：单个 UDP 数据报可能携带 N × 13 字节（例如网关批量上送反馈），接收端按 13 字节切分，尾部不足 13 字节的残片丢弃；
5. **反馈（可选）**：把 `0x3B7` 帧按同样格式回传到服务主机的 `local_port`，服务端解析 `DATA[0]/DATA[1]` 供 `get_feedback()` 读取，不参与控制；
6. **失联保护**：建议在网关/执行机构侧做 500 ms 级保护（超过该时间没收到新帧就停止夹爪、关闭灯光），避免网络中断后保持动作。

网关/联调侧解析示例（Python）：

```python
import socket

FRAME = 13
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 4001))
sock.settimeout(1.0)

while True:
    try:
        data, _ = sock.recvfrom(2048)
    except socket.timeout:
        stop_gripper(); light_off()
        continue
    for offset in range(0, len(data) - FRAME + 1, FRAME):
        chunk = data[offset:offset + FRAME]
        can_id = int.from_bytes(chunk[1:5], "big")
        if chunk[0] & 0x80 == 0 and can_id == 0x2A4:
            gripper, light = chunk[5], chunk[6]
            if gripper == 1:
                gripper_open()
            elif gripper == 2:
                gripper_close()
            elif gripper == 3:
                stop_gripper()
            light_on() if light else light_off()
```

#### 7.6.5 现场自检与联调

1. **不启动 MQTT 直接验证 UDP**（服务端会按 `system.json` 的 `control_udp` 发送）：

```powershell
# 使用 system.json 配置；顺序：连接上报 → 张开 → 停止 → 闭合 → 停止 → 灯开 → 灯关 → 断开补发停止
python scripts/_test_control_udp.py

# 临时指定网关地址/端口与上报周期
python scripts/_test_control_udp.py --host 192.168.1.141 --port 4001 --period 0.02

# 同时监听网关回传的 0x3B7 反馈
python scripts/_test_control_udp.py --listen-port 9100

# 只连接并周期上报（不动夹爪）
python scripts/_test_control_udp.py --connect-only
```

脚本每发一帧都会打印 13 字节报文（如 `08 00 00 02 A4 01 00 …`）与夹爪/灯光数值，和网关抓包逐条对照即可定位。

2. **通过 MQTT 验证**：启动服务并 `initialize` 后，

```powershell
python examples/mqtt_frontend_demo.py --task initialize
python examples/mqtt_frontend_demo.py --task set_manual   # 切到手动模式（灯光控制不限制模式）
python examples/mqtt_frontend_demo.py --task recognize --target-id CAN_A
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_A   # 抓取到位后上报闭爪
```

灯光通过 MQTT 主题 `xby/target_recognition/v1/down/light/control` 下发（响应发布在配置响应主题，并刷新 `up/status`）：

```powershell
mosquitto_pub -h 127.0.0.1 -t "xby/target_recognition/v1/down/light/control" -m '{"protocol":"xby.target_recognition.mqtt","version":"0.4","message_id":"light-1","timestamp":"2026-12-21T10:00:00.000+08:00","source":"frontend","target":"target_recognition","module_id":"trm-001","message_type":"request","payload":{"on":true}}'
```

此时在网关抓包/日志里应看到下一帧 DATA1 变为 `01`（`08 00 00 02 A4 03 01 …`）；再发 `{"on": false}` 应变回 `00`。

3. **看状态确认**：`down/status/get` 中 `devices.gripper.online` / `devices.light.online` 为 `true` 表示通道已连接；连接失败时 `device_errors.control_udp` 给出原因（未启用、主机不可达等）。若把 `gripper` 放进 `health.required_devices`，通道异常会让 `system_state=fault`。

#### 7.6.6 常见现象与处理

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 网关完全收不到报文 | `enabled=false`、`host`/`port` 写错、网关未监听 4001、防火墙拦截、不同网段 | 用 `_test_control_udp.py` 直连自检；核对 IP/端口；放行 UDP；确认网关侧端口 |
| 网关收到但 CAN 无输出 | `frame_info`/`control_id` 与网关期望不一致、字节序不符 | 抓包核对首字节 `08`、ID `00 00 02 A4`；确认网关按大端解析 |
| 夹爪不动 | DATA0 数值与网关映射不一致 | 对照报文第 6 字节（`01/02/03`）与网关分支 |
| 夹爪一直动不停 | 网关忽略了 `03`；或未做失联保护 | 网关侧实现 `03` 立即停电机，并加 500 ms 失联保护 |
| 抓取后 `gripper_result=not_closed` | 通道未连接（`devices.gripper.online=false`） | 看 `device_errors.control_udp`，按 7.6.2 修正配置后重启服务 |
| 灯光无反应但夹爪正常 | 网关只处理了 DATA0 | 网关解析 DATA1（`0` 关 / `1` 开） |
| 反馈读不到 | `local_port=0`，或网关未回传 `0x3B7` | 设置 `local_port`，确认网关反馈 ID 与 `feedback_id` 一致 |

---

## 8 状态、报警与安全机制

### 8.1 状态与能力

`up/status` 中二维码管线关键字段：

- `system_state`：`offline / idle / running / paused / manual_moving / manual_jogging / fault / emergency_stop` 等；
- `operation_mode`：`auto` / `manual`；
- `current_task_id`、`current_joints`（6 关节角度，deg）；
- `devices`：`depth_camera`（online/state，彩色分辨率）、`robot_arm`（online/initialized/enabled/motion_state/fault）、`gripper`（online/state/fault）、`light`；
- `health`：`required_devices`（配置的必需设备）、`required_ok`（是否全部就绪）、`failed`（失败设备列表），整体 `system_state` 按该清单推导；
- `algorithms`：`recognition.model = "qr_code"`，`localization.state = configured/uncalibrated`，`fusion.state = not_used`；
- `qr_calibration_version`、`qr_profiles`（各罐型 `size_verified` / `calibrated`）；
- `capabilities.automatic_grasp` 由 `qr_grasp.local.json` 的 `motion.enabled` 决定。

### 8.2 安全约束

1. 模式约束：识别/抓取任务仅 `auto` 模式接受；手动关节/点动仅 `manual` 模式接受。
2. 急停：`control/request` 的 `emergency_stop` 在任意模式立即生效，停止点动、绝对关节运动、采样罐、夹爪、机械臂运动。急停后手动运动一律拒绝，需先 `reset`。
3. 手动模式速度上限默认 30%；手动目标关节数必须为 6；点动方向必须为 `increase/hold/decrease`，全 `hold` 立即停止，超过 `manual_jog_timeout_s` 未收到新指令也会被看门狗停机。绝对关节运动与点动互相接管（见 7.5.2），任一时刻只有一种手动运动在执行。
4. 抓取管线的硬限位：J2 预检 ≥99.5° 拒绝、执行中 J2 >100° 停止；入口直线每步 10 mm、位置误差 >6 mm 或 J2 超限即停止。
5. 抓取失败或取消时服务会调用机械臂停止运动（`stop_motion`）；若停止失败进入 `fault`，需检查设备后重新 `initialize`。
6. 任务被 `stop` / `cancel` / 急停中止后，不续接旧轨迹；后续需 `reset` 再提交新的唯一 `task_id` 任务。
7. 不运动不抓取的检查：建议现场先只发识别任务确认识别位姿和稳定性，再允许抓取任务。

---

## 9 运行维护

1. **单实例**：同一设备上只运行一个 `run_mqtt_service.py` 且不要并行运行预览程序，避免抢占 D435 相机和 UDP 端口（`control_udp.local_port`）。
2. **日志**：控制台输出同时进入进程日志时，抓取流程日志带 `[grasp_preview]` 前缀；失败响应中的 `message` 一般包含最后 3 条流程日志。
3. **缓存目录**：`dataset/qr_observations/` 必须可写；移动工位或更换罐子后应清理/重采缓存。
4. **Broker 认证**：在 `config/config.py` 的 `MQTT_CONFIG` 中配置 `username`/`password`；服务使用 `client_id = target-recognition-{module_id}`，Last Will 为 retained 的 `up/status` 离线消息。
5. **重复消息**：服务对重复 `task_id` 的 QoS1 重发做幂等保护；前端重试请使用新的 `task_id`，或先查询任务状态/结果。
6. **断线**：MQTT 断开会触发运行中异步任务停止（`stop`）。重连后前端应主动发 `down/status/get` 刷新状态。
7. **重启**：重启会清除内存中的任务结果缓存，需重新 `initialize`。
8. **手动目标角**：直接编辑 `config/system.json` 的 `manual_joint` 段即可，下一次 `down/manual/joint/request` 立即生效，无需重启服务（每次请求都会重新读文件）。
9. **域控网页调试入口（客户终端使用）**：客户前端放一个按钮，用 `window.open('http://<域控IP>:8765', '_blank', 'noopener')` 打开域控上的界面（`scripts/mqtt_test_app.py`）。域控按纯前端模式启动，无需在域控打开浏览器，客户终端也无需安装 Python。

    `--client-only` 不创建本地 runtime/service，只把页面报文发到 broker 并订阅 `up/#` 回显，因此与 `run_mqtt_service` 不抢 `down/#`、不会同 client_id 互踢；页面状态取自已运行服务的 retained `up/status`。该模式下相机预览不可用（返回 503），起始位保存/回位由服务进程侧操作。界面无鉴权，仅限局域网使用。

    **Windows 域控**

    ```powershell
    python scripts\mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0 --http-port 8765
    New-NetFirewallRule -DisplayName "MQTT Test Web 8765" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow
    ```

    **Ubuntu 域控**（取 IP：`hostname -I`；ufw 默认拒绝入站，必须放行）

    ```bash
    python3 scripts/mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0 --http-port 8765
    sudo ufw allow 8765/tcp
    sudo ufw status verbose
    ```

    开机常驻（Ubuntu，路径按现场替换）：

    ```ini
    # /etc/systemd/system/mqtt-web.service
    [Unit]
    Description=MQTT Test Web UI
    After=network-online.target

    [Service]
    User=robot
    WorkingDirectory=/home/robot/lora_grasp
    ExecStart=/home/robot/lora_grasp/.venv/bin/python scripts/mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0 --http-port 8765
    Restart=always
    RestartSec=3

    [Install]
    WantedBy=multi-user.target
    ```

    ```bash
    sudo systemctl daemon-reload && sudo systemctl enable --now mqtt-web
    journalctl -u mqtt-web -f
    ```

    **访问与确认**：客户终端浏览器打开 `http://<域控IP>:8765`；顶栏能看到 `module_id`、报文日志持续出现 `up/heartbeat` 即表示已连到真实服务。若打不开，依次检查 `--http-host` 是否为 `0.0.0.0`、防火墙/安全组是否放行 8765、客户机与域控是否同网段。不要用不带 `--client-only` 的实例作为客户界面——那种模式操作的是该进程内的 Mock 运行时，真实设备不会响应。

---

## 10 故障排查表

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| 启动即报连接错误退出 | Broker 未启动、地址/端口不对、认证失败 | 先启动 Broker；核对 `--host/--port` 与 `MQTT_CONFIG`；检查用户名密码 |
| `initialize` 返回 `init_failed` | 机械臂连不上或相机初始化失败 | 查 `up/status.device_errors`；核对机械臂 IP/网线/SDK；关闭占用相机的程序；确认 USB3.0 连接 |
| 识别返回 `not_initialized` | 未初始化或设备就绪标志为 false | 先发 `initialize` 并确认 `accepted=true` |
| 识别失败 `qr_target_not_found` / 抓取失败 `qr_task_failed` | 码不在视野/太小/反光/距离不合适；`qr_grasp.local.json` 中 `T_flange_camera` 为空或未标定 | 检查 `grasp_preview_app.py` 交互预览识别是否正常；补全标定；按 `docs/qr_grasp.md` 调整距离/光照/尺寸 |
| 识别一直 `task_busy` | 上一次任务未结束，或重复任务仍在跑 | 等待结束；检查 `status.current_task_id`；不要复用同一 `task_id` |
| 任务返回 `mode_mismatch` | 在 `manual` 模式下发了识别/抓取，或在 `auto` 模式下发了手动指令 | `down/mode/set` 切换到对应模式 |
| 任务返回 `system_not_ready` / `reset_required` | 发生过停止、取消、急停或故障 | 发 `control/request` 的 `reset`（故障态需重新 `initialize`） |
| 抓取成功但 `gripper_result=not_closed` | 夹爪/灯光 UDP 通道未连接（`control_udp.enabled=false`、`host`/`port` 不通） | 检查 `control_udp` 配置与控制器端口/防火墙，看 `device_errors.control_udp`；按 7.6 自检 |
| `sample_can` 返回 `device_not_connected` | 采样罐执行机构未就绪（依赖机械臂工具端供电） | 确认机械臂连接；核对 `SAMPLE_CAN_CONFIG` |
| 手动运动/点动被拒绝 | 非手动模式、急停/故障、速度超限、关节数不对、`reset_required` | 按错误码提示处理；`hold` 全部回中停止点动；故障态需重新 `initialize` |
| 点动自己停了、状态回到 `idle` | 超过 `mode.manual_jog_timeout_s` 没有收到新的点动指令（看门狗触发），或 `movej_canfd` 被控制器拒绝（`motion_failed`） | 检查前端是否按 ≥200 ms 持续刷新拨杆状态、MQTT 是否掉线；SDK 拒绝时看服务端日志的返回码 |
| 手动关节返回 `target_file_missing` / `target_file_invalid` | 参数文件不存在、JSON 语法错误或 `target_joints_deg` 不是 6 元数组 | 检查 `config/system.json` 的 `manual_joint` 段，或请求里显式带 `joints` |
| 手动关节返回 `motion_preempted` / `motion_timeout` | 运动被新指令或点动接管，或 `timeout_ms` 内未到位后被停机 | 抢占属正常行为；超时需检查目标角是否超出关节限位、机械臂是否被遮挡、`speed_percent` 是否过低 |
| 提示 `unknown_target_id` | `target_id` 不在 `qr_grasp.local.json` 的 `cans` 中 | 使用 `CAN_A` / `CAN_B` 等已配置码内容 |

---

## 11 交付验收检查清单

- [ ] 依赖安装完成，`python -c "import paho, cv2, numpy, pyrealsense2, Robotic_Arm"` 可导入（按现场实际 SDK 安装方式）。
- [ ] Broker 可被服务与前端访问。
- [ ] `config/config.py` 中机械臂 IP、MQTT 地址、夹爪/采样罐配置与现场一致。
- [ ] `config/qr_grasp.local.json` 已按现场标定填写，且已备份。
- [ ] 正式启动命令带 `--runtime hardware --vision qr --qr-config config/qr_grasp.local.json`。
- [ ] 服务启动后前端收到 `up/heartbeat` 与 `up/status`。
- [ ] `initialize` 成功，状态各设备 `online=true`。
- [ ] `recognize` 返回 `success=true`，`recognition_result.pipeline=grasp_preview_app`。
- [ ] `grasp` 返回 `success=true`，机械臂按验证管线到达抓取位；闭爪结果与现场实际一致。
- [ ] 手动模式切换、手动关节/点动、急停、停止、复位流程验证通过。
- [ ] 故障场景（未初始化、模式不匹配、重复任务、相机占用）返回预期错误码。
- [ ] 若启用域控网页入口：已用 `--client-only` 启动、`--http-host` 为 `0.0.0.0`、8765 仅在内网放行，客户终端能打开并看到 `up/heartbeat`。

---

## 12 已知限制与说明

1. 二维码抓取管线（`grasp_preview_app.py`）使用操作员验证的固定几何与速度常量；`grasp` 请求中的几何/速度字段不覆盖这些常量。如需可配置化，需要重新验证后再评估改动。
2. 二维码管线的抓取任务整体执行时间未额外套用 MQTT 请求 `timeout_ms` 的总超时定时器；内部单帧识别使用 `auto_grasp.RECOGNIZE_TIMEOUT_MS`（配置调优值，且不小于 30 秒）。内部流程层有 J2 限位、误差校验和停止响应。
3. `recognize`/`grasp` 返回的 `location_result` 结构在二维码预览管线下与旧模型管线不同；前端请以 `success`、`status`、`failure_reason`、`grasp_result.gripper_result` 为主要判断依据。
4. 夹爪为开合指令的定时开环控制，无位置/夹持反馈（网关回传的 `0x3B7` 帧仅回显指令字节），`grasp_verified` 无法给出；夹牢与否需现场通过后续检测/人工确认。
5. 采样罐动作当前通过机械臂工具端电压脉冲实现（`rm_set_tool_voltage`），非独立 CAN 帧；如现场机构要求 CAN 帧，需按供应商协议扩展 `SAMPLE_CAN_CONFIG`。
6. 二维码管线不使用全局感知相机和多源融合（`fusion.state=not_used`），`config.py` 中的 `CAMERA_CONFIG` 仅用于 `--vision model` 模型路径。
7. `--vision model` 模型路径需要 Detectron2、权重文件等 `requirements.txt` 依赖，非本次二维码交付主路径。
8. `docs/qr_grasp.md` 第 6 节中关于 `plan_grasp` 的旧描述对应旧管线；以本交付文档和 `QRPreviewRuntime` 代码为准。
9. 手动关节绝对运动只做参数校验（关节数、速度、单位、blend），不做关节限位与自碰撞规划；`block` 字段不再改变响应时序，完成/失败一律以 `up/event` 的 `manual_motion_completed` 为准。
10. `config/system.json` 的 `manual_joint` 段当前只保存一套目标姿态；如需多套命名姿态，需要再扩展（现有协议未定义 `pose_name`）。
11. 域控网页入口（`mqtt_test_app.py --client-only`）是调试/验收用界面，无鉴权、不替代客户前端正式对接；使用期间需保持该进程常驻，进程退出后客户浏览器页面即无法刷新。

---

## 13 参考文档

- `docs/MQTT接口通信协议_V0.3.md`
- `docs/MQTT接口通信协议（20261203新增）.pdf`
- `docs/机械臂手动接口需求V2.xlsx`（夹爪/灯光控制字节语义依据，实现为 UDP，见 7.6）
- `docs/qr_grasp.md`
- `docs/目标识别模块集成开发技术协议V1.0_20261008.docx`
- `docs/目标识别与机械臂抓取项目计划_截至20261220.md`

---

## 附：本次交付代码变更摘要（2026-12-18）

| 文件 | 变更 |
| --- | --- |
| `communication/qr_runtime.py` | 新增 `_PreviewObserver`、`QRPreviewRuntime`；MQTT 二维码任务的 `recognize`/`grasp` 改为 `grasp_preview_app.run_once`；补充分辨率/标定加载 `gp.load_calibration`、`target_id` 校验与默认目标覆盖、夹爪闭爪逻辑 |
| `scripts/run_mqtt_service.py` | `--vision qr` 由 `QRRecognitionRuntime` 切换为 `QRPreviewRuntime` |
| `scripts/mqtt_test_app.py` | 删除 `ScriptQrRuntime` 及 lambda 递归覆盖，统一使用 `QRPreviewRuntime` |

---

## 附：V1.1 代码变更摘要（2026-12-20）

> 说明：本表记录 V1.1 引入的 CAN 实现；V1.2 补丁 2 已把 CAN 全部移除、只保留 UDP（见文末「V1.2 补丁 2 代码变更摘要」），表中 CAN 相关条目仅作历史参考。

| 文件 | 变更 |
| --- | --- |
| `communication/control_can.py` | 新增：0x204 控制帧 20 ms 周期发送、0x3B7 反馈解析，夹爪与灯光共用同一设备 |
| `communication/control_udp.py` | 新增：夹爪/灯光 UDP2CAN 输出（13 字节定长帧、连接即上报、变化即补发、默认 20 ms 重发、断开补发停止、`0x3B7` 反馈解析） |
| `communication/control_link.py` | 新增：按 `manual_control.transport`（`can`/`udp`/`auto`）创建控制设备 |
| `gripper/gripper.py` | 张开/闭合改发 `0x1`/`0x2`，按 `GRIPPER_CONFIG` 时长后补发 `0x3`；删除速度模式与 RPM 配置 |
| `communication/hardware_runtime.py` | 夹爪与灯光共用 `CONTROL_CAN_CONFIG` 设备；手动关节运动改为后台异步执行并与点动互相接管；支持从参数文件读取目标角；`stop/pause/急停/reset` 中止绝对运动 |
| `communication/manual_motion.py` | 新增 `load_joint_target()`，读取并校验目标角参数文件 |
| `communication/mqtt_service.py` | `manual/joint/request` 不再依赖 `block`，完成/失败统一走 `up/event` |
| `communication/mock_runtime.py` | 同步支持目标文件与 `target_source`，响应时序与硬件运行时一致 |
| `communication/qr_runtime.py` | 初始化时一并连接灯光 CAN；手动关节门禁放行 `manual_moving`（支持新目标抢占） |
| `config/config.py` | 新增 `CONTROL_CAN_CONFIG`、`MANUAL_JOINT_CONFIG`；删除 `GRIPPER_CAN_CONFIG`、`CAN_GATEWAY_CONFIG` |
| `config/manual_joint_targets.json` | 新增：手动关节目标角参数文件（V1.2 已并入 `system.json` 的 `manual_joint` 段） |
| `communication/gripper_can.py`、`communication/can_gateway.py` | 删除（旧速度模式舵机协议、MQTT→CAN 灯光网关） |
| `scripts/_test_control_can.py` | 新增：0x204 夹爪/灯光现场自检（替代原 `_test_gripper_can.py`） |
| `tests/test_can_gripper.py`、`tests/test_hardware_jog.py` | 新增/重写 CAN 帧、夹爪指令、异步绝对运动、链路接管与目标文件用例（全套 40 项通过） |
| `README.md`、`docs/qr_grasp.md` | 同步 0x204 协议、目标参数文件与手动关节异步语义 |

### V1.1 现场自检命令

```powershell
# 夹爪/灯光自检：V1.2 补丁 2 起 CAN 自检脚本已删除，改用 UDP 自检（见 7.6.5）
python scripts/_test_control_udp.py

# 手动关节：使用参数文件 target_joints_deg
python examples/mqtt_frontend_demo.py --task set_manual
python examples/mqtt_frontend_demo.py --task manual_joint

# 手动关节：临时指定目标
python examples/mqtt_frontend_demo.py --task manual_joint --joints 0 -20 90 0 50 0 --speed 10
```

---

## 附：V1.2 代码变更摘要（2026-12-20）

| 文件 | 变更 |
| --- | --- |
| `config/system.json` | 新增：唯一参数文件，合并原 `config/config.py` 全部常量并新增 `health`、`manual_joint` 段 |
| `config/config.py` | 改为加载器：读取 `system.json`、展开相对路径、导出同名常量 |
| `config/manual_joint_targets.json` | 删除，内容并入 `system.json` 的 `manual_joint` 段（仍为每次请求热读取） |
| `config/qr_grasp.example.json` | 写入与 `local` 相同的出厂标定参数，并开启 `motion.enabled`，客户默认可直接测试抓取 |
| `communication/health.py` | 新增：按 `required_devices` 评估整体健康度 |
| `communication/hardware_runtime.py` | `initialize` 的 `accepted` 改按必需设备清单判定；`status` 增加 `health` 并据此推导 `system_state`；手动目标角改读 `system.json` |
| `communication/qr_runtime.py` | `initialize` 改按必需设备清单判定，失败时返回 `required device unavailable: ...` |
| `communication/mock_runtime.py` | 同步目标角读取方式（`system.json` + `manual_joint` 段） |
| `examples/mqtt_frontend_demo.py` | `--joints` 省略时走 `system.json` 的 `manual_joint` 段 |
| `tests/test_config_health.py` | 新增：参数文件加载、路径展开、必需设备清单与状态推导用例 |
| `tests/test_control_udp.py` | 新增：UDP 报文内容/序号/停止补发、配置校验、夹爪开合时序用例（补丁 2 后含运行时共享设备与 Gripper 用例，全套 55 项通过） |
| `communication/jog_controller.py` | `hold` 不再 join、20 Hz 流式不变、新增 `manual_jog_timeout_s` 失联看门狗与 `jog_timeout`/`motion_failed` 回调 |
| `tests/test_hardware_jog.py` | 新增看门狗、`hold` 不阻塞、幂等重复指令用例 |
| `scripts/qr_calibrate.py` | 新增：二维码标定向导（码区边长 / TCP 距离 / 手眼采集 / 抓取示教 / 开启抓取） |
| `README.md`、`docs/qr_grasp.md` | 同步单参数文件与健康判定说明 |

### V1.2 现场自检命令

```powershell
# 参数文件与健康判定单元测试
python -m unittest tests.test_config_health -v

# 只改参数文件后重启服务生效（manual_joint 段除外）
python scripts/run_mqtt_service.py --runtime hardware --vision qr --qr-config config/qr_grasp.local.json

# 验证整体状态：把 health.required_devices 改为 ["robot_arm","camera","gripper"]，
# 不接夹爪启动后 down/status/get 应看到 system_state=fault、health.failed=["gripper"]
```

---

## 附：V1.2 补丁 2 代码变更摘要（2026-12-21，夹爪/灯光 UDP-only）

| 文件 | 变更 |
| --- | --- |
| `communication/control_can.py` | 删除：`0x204`/`0x3B7` CAN 实现整体移除 |
| `communication/control_link.py` | 删除：不再需要 `can`/`udp`/`auto` 传输选择，链路固定 UDP |
| `gripper/gripper.py` | `create_gripper()` 直接按 `control_udp.enabled` 创建 `ControlUdpDevice`；开合语义不变（上报 `open`/`close`，按时长后补发 `stop`） |
| `communication/hardware_runtime.py` | 构造参数改为 `control_udp=`；`_ensure_gripper()` / `_ensure_light()` 共用同一 UDP 设备；错误键与提示统一为 `control_udp` |
| `config/config.py` | 删除 `CONTROL_CAN_CONFIG`、`MANUAL_CONTROL_CONFIG`，仅保留 `CONTROL_UDP_CONFIG` |
| `config/system.json` | 删除 `control_can`、`manual_control` 两段；`control_udp.enabled` 默认改为 `true` |
| `scripts/_test_control_can.py`、`scripts/_test_gripper_zlg32.py`、`scripts/_diag_*.py` | 删除：CAN 自检与 ZLG 适配器诊断脚本 |
| `tests/test_can_gripper.py` | 删除；夹爪开合、运行时共享设备的用例迁入 `tests/test_control_udp.py`（改用 `control_udp=`） |
| `tests/test_config_health.py` | 断言由 `CONTROL_CAN_CONFIG` 改为 `CONTROL_UDP_CONFIG.send_period_s` |
| `requirements.txt`、`requirements-qr.txt` | 删除 `python-can` 依赖 |
| `README.md`、`docs/qr_grasp.md`、本交付文档 | 同步为 UDP-only，补充报文格式、控制器实现要求与联调自检 |

### V1.2 补丁 2 自检命令

```powershell
# 单元测试（UDP 报文、序号、断开补发停止、配置校验、夹爪开合、运行时共用设备）
python -m unittest tests.test_control_udp -v
python -m unittest discover -s tests -v

# 夹爪/灯光 UDP 现场自检（不启动 MQTT）
python scripts/_test_control_udp.py --host 192.168.1.141 --port 4001

# 启动正式服务后，用 down/light/control 与 grasp 验证网关侧收到 DATA1 / DATA0 字节变化
python scripts/run_mqtt_service.py --runtime hardware --vision qr --qr-config config/qr_grasp.local.json
```
