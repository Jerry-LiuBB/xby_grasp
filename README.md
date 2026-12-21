# 机械臂视觉抓取工程

使用 RealSense D435、RealMan 机械臂和夹爪的视觉抓取工程。当前默认提供二维码定位方案：A、B 两种罐子分别贴 `CAN_A`、`CAN_B`，二维码贴在罐体右侧支架外平面；相机安装在机械臂末端，使用手眼标定和实时机器人位姿转换坐标。

MQTT 后端服务交付以 [交付文档_MQTT后端服务_v1.2.md](docs/交付文档_MQTT后端服务_v1.2.md) 为准，本文档与其冲突之处以交付文档为准。

二维码快速开始：打印 [30×30 mm 标签](assets/qr/print.html)，运行 `python main.py` 打开识别预览。S 保存观测，Q 退出。仓库中的 `config/qr_grasp.example.json` 已写入出厂标定与抓取参数（`motion.enabled=true`），`--qr-config` 默认就指向它，启动服务即可测试识别/抓取；若要改用现场自己的标定，运行 `python scripts/qr_calibrate.py` 按向导重新标定（详见 [docs/qr_grasp.md](docs/qr_grasp.md) 3.1）。

MQTT 二维码识别/抓取使用与 [scripts/grasp_preview_app.py](scripts/grasp_preview_app.py) 相同的操作员验证管线：多帧识别取中值后，按操作员给定固定几何（罐心在二维码 X 轴 -50 mm、法兰距罐心 172 mm，夹爪沿二维码 Z 轴逼近）计算抓取位姿；逆解采用多 seed 选择，关节小步走到悬停后以 10 mm 直线进入；预检 J2 ≤ 99.5°，执行过程 J2 不超过 100°。标定、示教和验证步骤见 [二维码抓取使用说明](docs/qr_grasp.md)。该路径使用 `pip install -r requirements-qr.txt`，不依赖 Detectron2 或模型训练；原模型识别和训练仍可通过 `--vision model` 使用。

## 项目概述

本工程实现以下功能：
- 使用 RealSense D435 相机采集彩色图像和深度图像
- 普通二维码识别、位姿估计、末端手眼变换和双罐型识别
- 多帧识别取中值、离散度校验、抓取过程停止/取消处理和 MQTT 重复任务保护
- MQTT 自动/手动模式切换、手动关节运动与摇杆点动、状态/心跳/报警、参数配置和样本罐控制
- 使用 Detectron2 Mask R-CNN 模型进行物体检测和实例分割
- 支持自定义数据集训练专属检测模型
- 通过深度信息计算物体的三维坐标
- 基于检测结果估计物体位姿
- 控制 RealMan 机械臂执行抓取动作
- 使用夹爪接口控制末端夹爪

## 硬件要求

| 设备 | 型号 | 说明 |
|------|------|------|
| 机械臂 | RealMan 系列 | 使用 RealMan 官方 Python SDK |
| 相机 | Intel RealSense D435 | 深度相机 |
| 夹爪 | UDP2CAN 网关输出 + 定制夹持板 | 夹爪/灯光按《UDP2CAN 协议》封装成 13 字节帧发往网关（默认 `192.168.1.141:4001`），字节语义见 `docs/机械臂手动接口需求V2.xlsx` |
| 控制器 | PC | Windows/Linux，建议配置 GPU |

## 软件环境

### 操作系统
- Windows 10/11 或 Ubuntu 22.04（Jetson 平台按项目技术协议部署）

### Python 版本
- 二维码路径：Python 3.9 及以上；原训练环境建议 Python 3.9 ~ 3.11。

### 原模型完整环境依赖库

以下安装步骤面向原模型和训练环境；二维码方案按 [独立说明](docs/qr_grasp.md) 安装即可。
```
numpy==1.26.4
opencv-python==4.9.0.80
pyrealsense2==2.55.1.56
scipy==1.12.0
torch==2.1.0
torchvision==0.16.0
detectron2@git+https://github.com/facebookresearch/detectron2.git@v0.6
paho-mqtt==1.6.1
Robotic_Arm
```

## 安装步骤

### 1. 安装 RealSense SDK

#### Windows
下载并安装 Intel RealSense SDK：
```
https://dev.intelrealsense.com/docs/windows-setup
```

#### Ubuntu
```bash
sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
sudo apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
echo "deb https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/realsense-public.list
sudo apt-get update
sudo apt-get install librealsense2-dkms
sudo apt-get install librealsense2-utils
sudo apt-get install librealsense2-dev
```

### 2. 创建虚拟环境

```bash
conda create -n lora_grasp python=3.10
conda activate lora_grasp
```

或使用 venv：
```bash
python -m venv venv
source venv/bin/activate  # Linux/Mac
venv\Scripts\activate     # Windows
```

### 3. 安装 PyTorch

根据系统和 GPU 配置安装：

#### CUDA 版本（推荐）
```bash
pip3 install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu121
```

#### CPU 版本
```bash
pip3 install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cpu
```

### 4. 安装 Detectron2

```bash
pip install 'git+https://github.com/facebookresearch/detectron2.git@v0.6'
```

如果安装失败，尝试以下方式：
```bash
git clone https://github.com/facebookresearch/detectron2.git
cd detectron2
git checkout v0.6
pip install -e .
```

### 5. 安装项目依赖

```bash
pip install -r requirements.txt
```

### 6. 安装 RealMan Python SDK

项目已在 `requirements.txt` 中加入官方 SDK 包。如需单独安装：

```bash
pip install Robotic_Arm
```

SDK 使用入口为：

```python
from Robotic_Arm.rm_robot_interface import *
```

官方 SDK 要求 Python 3.9 及以上，支持 Windows、Linux x86 和 Linux ARM。

### 7. 安装 pyrealsense2

```bash
pip install pyrealsense2
```

## 配置说明

### 配置文件路径
`config/system.json` —— 所有可配置参数集中在该文件（机械臂、相机、夹爪、UDP 上报、MQTT、模式、手动、健康判定、算法与训练参数）。

`config/config.py` 已改为加载器：读取 `config/system.json` 并把各段导出为 `ROBOT_CONFIG`、`CAMERA_CONFIG` 等常量，业务代码的导入方式不变。路径类字段（键名以 `_path`/`_dir`/`_file` 结尾）写相对项目根目录的路径，加载时自动展开为绝对路径。

修改 `system.json` 后需重启服务生效；例外是 `manual_joint` 段（手动关节目标角），每次请求都会重新读取，改完即时生效。

二维码手眼标定仍保存在独立的 `config/qr_grasp.local.json`（由标定流程生成/覆写），`system.json` 不包含该文件内容。

### 主要配置项

#### 机器人配置
```python
ROBOT_CONFIG = {
    "host": "192.168.1.18",      # 机械臂控制器IP地址
    "port": 8080,                 # 通信端口
    "timeout": 10,                # 通信超时时间（秒）
    "sdk_timeout_ms": 10000,       # SDK接口超时时间（毫秒）
    "sdk_log_level": 3,            # SDK日志级别
    "run_mode": None,              # 可选：机械臂运行模式，None表示不主动设置
    "default_speed": 30,          # 默认运动速度（0-100）
    "default_blend_radius": 0,    # 默认交融半径（0-100）
    "default_block": 1,            # 1表示阻塞等待运动完成
    "joint_unit": "deg",           # movej关节输入单位：deg或rad
}
```

#### 相机配置
```python
CAMERA_CONFIG = {
    "width": 848,                 # 图像宽度
    "height": 480,                # 图像高度
    "fps": 90,                    # 深度流帧率（D435确认配置）
    "depth_fps": 90,              # 深度流帧率
    "color_fps": 30,              # 彩色流使用设备支持的帧率
    "colorizer_scheme": 9,        # 深度图着色方案
    "min_distance": 0.2,          # 最小检测距离（米）
    "max_distance": 1.73,         # 最大检测距离（米）
    "preset": "High Accuracy",    # D435 深度高精度预设
    "enable_spatial_filter": True, # 空间滤波
    "enable_temporal_filter": True,# 时间滤波
    "enable_hole_filling": False,  # 结构孔项目不要填充真实孔洞深度
}
```

二维码管线的相机分辨率取自 `config/qr_grasp.local.json` 的 `camera.color_size`（未配置时默认 1280×720）；上述 `CAMERA_CONFIG` 主要用于 `--vision model` 模型管线。

#### 夹爪与灯光（UDP2CAN 输出）配置
```python
GRIPPER_CONFIG = {
    "open_duration_s": 1.0,     # 张开行程时间，到时自动发停止
    "close_duration_s": 1.0,    # 闭合行程时间，到时自动发停止
}

CONTROL_UDP_CONFIG = {
    "enabled": True,            # 实机使用前改为 True
    "host": "192.168.1.141",    # UDP2CAN 网关 IP
    "port": 4001,               # UDP2CAN 网关接收端口
    "local_port": 0,            # 非 0 时监听该端口，接收 0x3B7 反馈
    "send_period_s": 0.02,      # 周期重发间隔（与原 CAN 控制帧一致）
    "receive_timeout_s": 0.1,
    "frame_info": 8,            # 0x08 标准帧 / 0x88 扩展帧
    "control_id": 676,          # 0x2A4 控制帧
    "feedback_id": 951,         # 0x3B7 反馈帧
    "gripper_codes": {"none": 0, "open": 1, "close": 2, "stop": 3},
    "light_codes": {"off": 0, "on": 1},
}
```

夹爪和灯光共用一帧 `0x2A4` 控制报文，按《UDP2CAN 协议》封装成 **13 字节定长 UDP 报文**发给网关，由网关转成 CAN 帧：`08 00 00 02 A4 <DATA0..DATA7>`，其中 `DATA0` 是夹爪指令（0 无效 / 1 张开 / 2 闭合 / 3 停止），`DATA1` 是灯光指令（0 关 / 1 开），`DATA2..7` 预留 0。连接后立即发送、指令变化立即补发、默认每 20 ms 重发、断开时补发停止；协议没有位置/限位反馈，开合按 `GRIPPER_CONFIG` 的时长执行，到时自动补发 `stop`。CAN 适配器（USBCANFD-200U、zlgcan）已移除，夹爪与灯光只走 UDP2CAN。

报文示例（夹爪闭合、灯光打开）：

```text
08 00 00 02 A4 02 01 00 00 00 00 00 00
```

网关侧建议做 500 ms 失联保护（超过该时间没收到报文就自行停止夹爪并关灯）。现场自检：`python scripts/_test_control_udp.py --host 192.168.1.141 --port 4001`。采样罐 `sample_can` 接口通过机械臂工具端电压脉冲实现（`rm_set_tool_voltage`，默认 24 V 打开、0 V 关闭），动作类型和脉宽见 `SAMPLE_CAN_CONFIG`；未连接机械臂时返回 `device_not_connected`。

#### 手眼标定配置
```python
CALIBRATION_CONFIG = {
    "camera_to_robot_transform": [  # 相机到机器人坐标系变换矩阵
        [1.0, 0.0, 0.0, 0.3],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.5],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "intrinsic_matrix": [          # 相机内参矩阵
        [617.173, 0.0, 321.376],
        [0.0, 617.339, 247.521],
        [0.0, 0.0, 1.0],
    ],
    "distortion_coefficients": [0.0, 0.0, 0.0, 0.0, 0.0],
}
```

#### MQTT 配置
```python
MQTT_CONFIG = {
    "host": "127.0.0.1",         # Broker 地址（可用 --host 覆盖）
    "port": 1883,                # Broker 端口（可用 --port 覆盖）
    "module_id": "trm-001",      # 模块编号（可用 --module-id 覆盖）
    "client_id": None,           # 默认 target-recognition-{module_id}
    "topic_base": "xby/target_recognition/v1",
    "username": None,            # Broker 启用认证时在此填写
    "password": None,
    "keepalive_s": 30,
    "clean_session": True,
    "heartbeat_interval_s": 2,
}
```

#### 目标物体配置
```python
OBJECT_CONFIG = {
    "target_height": 0.20,        # 目标物体高度（米）
    "target_diameter": 0.115,     # 目标物体直径（米）
    "target_radius": 0.0575,      # 目标物体半径（米）
    "grip_offset_z": 0.10,        # 抓取高度偏移（米）
}
```

#### Detectron2 配置
```python
DETECTRON2_CONFIG = {
    "base_model": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",
    "confidence_threshold": 0.7,   # 置信度阈值
    "device": "cuda",              # 运行设备（cuda/cpu）
    "num_classes": 2,              # 初版类别：sample_can、solid_sample
    "class_names": ["sample_can", "solid_sample"],
    "target_class_id": 0,          # 目标类别ID
    "custom_model_path": "models/model_final.pth",  # 自定义模型路径
    "use_custom_model": True,      # 是否使用自定义模型
}
```

#### 训练配置
```python
TRAIN_CONFIG = {
    "dataset_dir": "dataset",      # 数据集目录
    "output_dir": "models",        # 模型输出目录
    "num_workers": 4,              # 数据加载线程数
    "batch_size": 2,               # 批处理大小
    "learning_rate": 0.00025,      # 学习率
    "num_epochs": 50,              # 训练轮数
    "eval_period": 5,              # 评估间隔（轮数）
    "checkpoint_period": 5,        # 保存间隔（轮数）
    "pretrained_weights": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",  # 预训练权重
}
```

## 使用方法

### 1. 连接硬件

1. 连接 RealSense D435 相机到 PC
2. 通过网络连接 RealMan 机械臂控制器
3. 确保夹爪已正确连接到机械臂末端

### 2. 运行程序

```bash
python main.py
```

默认打开二维码预览，不连接机械臂。原模型抓取程序使用 `python main.py --vision model`。

### 2.1 运行 MQTT 通信服务

联调或生产前先启动 MQTT Broker（本服务不启动 Broker），例如本机 `127.0.0.1:1883`。

正式启动（生产环境，必须显式选择 `hardware` 和现场 QR 标定文件）：

```powershell
python scripts/run_mqtt_service.py ^
  --runtime hardware --vision qr ^
  --qr-config config/qr_grasp.local.json ^
  --host 127.0.0.1 --port 1883 --module-id trm-001
```

`--runtime` 默认为 `mock`，`--qr-config` 默认指向 `config/qr_grasp.example.json`（已含出厂标定、`motion.enabled=true`）；不加参数不会连接真实设备。

无硬件联调与内部测试台（`mqtt_test_app.py` 仅用于内部联调，不是客户生产入口）：

```powershell
python scripts/run_mqtt_service.py --runtime mock
python scripts/mqtt_test_app.py --hardware
python scripts/mqtt_test_app.py --broker-host 127.0.0.1
```

域控上提供网页调试入口（客户终端只需浏览器，不装 Python；客户前端放一个按钮打开 `http://<域控IP>:8765` 即可）：

```powershell
# 纯前端模式：不启动本地 runtime/service，只收发 broker 报文，
# 不会和正在运行的 run_mqtt_service 抢 down/# 或同 client_id 互踢
python scripts/mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0
```

```bash
# Ubuntu 域控（取 IP：hostname -I；ufw 默认拒绝入站）
python3 scripts/mqtt_test_app.py --client-only --broker-host 127.0.0.1 --http-host 0.0.0.0 --http-port 8765
sudo ufw allow 8765/tcp
```

客户终端浏览器打开 `http://<域控IP>:8765`；域控不需要打开浏览器，也不需要桌面会话，可用 systemd 常驻（示例见交付文档 9.9）。

注意：`--client-only` 下相机预览与“保存/回起始位”不可用（这两项依赖运行服务的进程）；该界面定位为调试入口，不是客户生产前端。未加 `--client-only` 时页面驱动的是本进程内的 Mock/硬件运行时（回环），或本进程自己起的服务（broker 模式），请勿与 `run_mqtt_service` 同机同时使用相同 `module_id`。

前端侧可用示例脚本发送初始化、识别或抓取任务：

```powershell
python examples/mqtt_frontend_demo.py --task initialize
python examples/mqtt_frontend_demo.py --task set_auto
python examples/mqtt_frontend_demo.py --task recognize --target-id CAN_A
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_A
```

模式切换与手动关节控制（V0.3 新增）：

```powershell
# 切换到手动模式，然后低速逐关节运动（速度百分比可用 --speed 调整）
python examples/mqtt_frontend_demo.py --task set_manual
python examples/mqtt_frontend_demo.py --task manual_joint --joints 0 -20 90 0 50 0 --speed 10
# 省略 --joints 时读取 config/system.json 的 manual_joint 段（改文件即时生效，无需重启）
python examples/mqtt_frontend_demo.py --task manual_joint
# 绝对关节指令是独立链路：应答只表示已接受，完成/失败由 up/event 的 manual_motion_completed 通知；
# 下发新目标会自动停掉正在运行的点动，运动中途收到点动会中断绝对运动并交给拨杆接管

# 20261203 新增：六关节连续点动，全 hold 即停止
# directions 依次对应关节 1~6：increase=拨杆朝上（角度增大），decrease=朝下，hold=居中
# 角速度 = manual_jog_deg_per_s_per_percent × speed（默认 0.2°/s/%）
python examples/mqtt_frontend_demo.py --task manual_jog --directions increase hold hold hold hold hold --speed 10
python examples/mqtt_frontend_demo.py --task manual_jog --directions hold hold hold hold hold hold

# 20261203 新增：采样罐动作（通过机械臂工具端 24 V 脉冲实现，见 SAMPLE_CAN_CONFIG）
python examples/mqtt_frontend_demo.py --task sample_can --action motor1_extend

# 切回自动模式后才能下发识别和抓取任务
python examples/mqtt_frontend_demo.py --task set_auto
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_A
```

说明：

- MQTT 二维码 `recognize` / `grasp` 与 `scripts/grasp_preview_app.py` 行为一致（`QRPreviewRuntime`）；抓取成功后若 UDP 夹爪通道已连接会执行闭爪。
- 抓取几何、速度和 J2 限位常量位于 `scripts/grasp_preview_app.py` 顶部，修改后需重启服务；MQTT 请求中的 `grasp` 参数不覆盖二维码管线参数。
- 二维码抓取不要求本地配置里的 `motion.enabled`，但需要完整的现场标定 `config/qr_grasp.local.json`（`T_flange_camera`、`T_flange_tcp`、二维码尺寸等）。
- 原模型孔位流程（`hole_recognize`、`hole_grasp`）需使用 `--runtime hardware --vision model`，不是本次二维码交付的主路径。
- 标定完成后，可先不启动 MQTT，直接用一次性脚本验证完整视觉抓取：

```powershell
python scripts/run_grasp_once_camera.py --qr-config config\qr_grasp.local.json --target-id CAN_A --recognize-only
python scripts/run_grasp_once_camera.py --qr-config config\qr_grasp.local.json --target-id CAN_A
```

接口与交付细节见：

- [交付文档_MQTT后端服务_v1.2.md](docs/交付文档_MQTT后端服务_v1.2.md)
- [MQTT接口通信协议_V0.3.md](../docs/MQTT接口通信协议_V0.3.md)
- [MQTT接口通信协议（20261203新增）.pdf](docs/MQTT接口通信协议（20261203新增）.pdf)

### 3. 原模型模式操作流程（--vision model）

程序启动后会自动执行以下流程：

1. **初始化相机** - 启动 RealSense 相机并配置参数
2. **初始化检测器** - 加载自定义训练模型或预训练模型
3. **连接机器人** - 通过 RealMan 官方 Python SDK 建立机械臂连接
4. **连接夹爪与灯光 UDP** - 绑定 UDP 通道并开始周期上报（连接后立即上报，默认 200 ms 重发）
5. **物体检测** - 实时检测目标物体
6. **位姿估计** - 根据检测结果计算物体位姿
7. **坐标转换** - 将像素坐标转换为机器人坐标
8. **抓取执行** - 控制机械臂执行抓取动作
9. **释放物体** - 按 Enter 键释放物体，按 ESC 键退出

### 4. 原模型模式抓取流程详解

```
1. Open Gripper          - 张开夹爪
2. Move to Approach      - 移动到抓取前位置（目标上方15cm）
3. Move to Grasp         - 移动到抓取位置（目标中心）
4. Close Gripper         - 闭合夹爪抓取物体
5. Lift Object           - 抬起物体
6. Release Object        - 释放物体
7. Return to Home        - 返回初始位置
```

## 自定义模型训练

### 整体流程

```
1. 数据采集        - 使用相机采集物体图像
2. 数据标注        - 使用标注工具标注物体位置和掩膜
3. 模型训练        - 使用 Detectron2 训练专属模型
4. 模型评估        - 评估训练结果
5. 部署使用        - 将训练好的模型用于抓取
```

## 孔位抓取识别模型

针对当前夹爪需要契合物体两侧孔位的抓取方式，工程新增了孔位关键点模型。它不只输出目标框，而是输出两侧孔位中心、孔位安装面参考点，并结合深度图计算 `pre_grasp_pose`、`insert_pose` 和 `retreat_pose`。

### 数据集格式

数据集放在：

```text
dataset/hole_grasp/
├── images/
├── train.json
└── val.json
```

标注格式使用 COCO keypoints。关键点名称见 `config/config.py` 中的 `HOLE_KEYPOINT_CONFIG["keypoint_names"]`。

详细采集和标注建议见 `../docs/孔位抓取识别模型方案.md`。

### 训练孔位关键点模型

```bash
python vision/train_hole_keypoint.py --mode train --dataset-dir dataset/hole_grasp
```

### 评估模型

```bash
python vision/train_hole_keypoint.py --mode eval --dataset-dir dataset/hole_grasp --model-path models/hole_keypoint/model_final.pth
```

### 单图推理

```bash
python scripts/run_hole_grasp_detection.py --image test.jpg --depth test_depth.png --output annotated.jpg
```

推理输出会包含孔位 2D 坐标；如果提供深度图，还会输出机器人坐标系下的孔位和抓取位姿。

### 1. 数据采集

#### 使用相机采集（推荐）

```bash
python tools/label_tool.py --mode collect
```

点击相机预览窗口后，按 `S` 或空格保存一组彩色图和深度图，按 `Q` 或 `Esc` 退出。
预览窗口会显示本次保存数量及保存成功或失败的提示。

彩色图保存到 `dataset/images/`，经过 D435 High Accuracy 预设和深度滤波、对齐到彩色图的
16 位深度图保存到 `dataset/depth/`。对应文件使用相同编号，例如 `image_0000.jpg`
和 `image_0000.png`；`dataset/depth_scale.json` 记录设备实际 depth scale。
保存支持 Windows 中文路径，重新启动后从已有最大编号继续，避免覆盖已有图像。

#### 手动准备

将物体图像放入 `dataset/images/` 目录，建议采集 100-200 张不同角度、不同光照条件下的物体图像。

### 2. 数据标注

```bash
python tools/label_tool.py --mode label
```

可以指定图像目录，并从指定索引开始标注（索引从 0 开始）：

```bash
python tools/label_tool.py --mode label --image-dir dataset/images --start-index 1
```

窗口显示当前图片序号、类别、目标框数量和保存状态。左键拖动创建目标框，
需要重画时先按 `D` 删除最后一个框。切换图片时自动保存当前标注，快捷键支持大小写。

标注工具使用说明：

| 操作 | 说明 |
|------|------|
| 左键拖拽 | 绘制 bounding box |
| 右键点击 | 绘制分割掩膜（可选） |
| 1 / 2 | 选择 `sample_can` / `solid_sample` 类别 |
| n | 下一张图像 |
| p | 上一张图像 |
| d | 删除最后一个标注 |
| c | 清除掩膜 |
| s | 保存当前标注 |
| q / Esc | 退出并保存 |

标注数据保存到 `dataset/train.json`，格式为 Detectron2 数据记录列表；
目标框使用 `[x1, y1, x2, y2]` 像素坐标，`category_id` 从 0 开始。
图像和掩膜支持 Windows 中文路径，JSON 使用 UTF-8 保存。
采集图像、标注、深度比例文件和预览日志默认保留在本地，不纳入 Git 提交。

### 3. 数据集准备

#### 数据集结构

```
dataset/
├── images/           # 图像文件
│   ├── image_0001.jpg
│   ├── image_0002.jpg
│   └── ...
├── masks/            # 掩膜文件（可选）
│   ├── image_0001_mask.png
│   └── ...
├── train.json        # 训练集标注
└── val.json          # 验证集标注
```

#### 划分训练集和验证集

将标注好的图像按 8:2 比例划分为训练集和验证集，分别保存为 `train.json` 和 `val.json`。

### 4. 模型训练

```bash
python vision/train.py --mode train
```

训练参数说明：
- 预训练模型：使用 COCO 预训练的 Mask R-CNN R50 FPN
- 学习率：0.00025
- 批大小：2
- 训练轮数：50

训练过程中会在 `models/` 目录保存模型权重和训练日志。

### 5. 模型评估

```bash
python vision/train.py --mode eval
```

评估指标包括：
- mAP（mean Average Precision）
- AP50、AP75 等不同 IoU 阈值下的精度

### 6. 单图推理测试

```bash
python vision/train.py --mode infer --image-path test.jpg
```

测试训练好的模型在单张图像上的检测效果。

### 7. 部署模型

训练完成后，模型权重会保存到 `models/model_final.pth`。系统会自动加载该模型进行检测。

如果需要使用其他模型，修改配置：

```python
DETECTRON2_CONFIG = {
    "custom_model_path": "path/to/your/model.pth",
    "use_custom_model": True,
}
```

## 代码结构

```
lora_grasp/
├── config/
│   ├── system.json            # 唯一参数文件：设备、MQTT、模式、健康判定、算法等
│   ├── config.py              # 加载 system.json 并导出为模块常量
│   ├── qr_grasp.example.json  # 二维码配置（出厂标定，默认可直接使用）
│   └── qr_grasp.local.json    # 现场标定配置（本地生成，不提交 Git）
├── communication/
│   ├── mqtt_service.py        # MQTT 后端服务主流程
│   ├── protocol.py            # Topic 定义与消息封装
│   ├── qr_runtime.py          # 二维码识别抓取运行时（QRPreviewRuntime）
│   ├── hardware_runtime.py    # 通用硬件运行时（手动运动/点动/采样罐/状态）
│   ├── mock_runtime.py        # 无硬件 Mock 运行时
│   ├── manual_motion.py       # 模式切换与手动运动校验
│   ├── health.py              # 按必需设备清单推导系统整体状态
│   ├── module_config.py       # 运行期参数配置
│   ├── sample_can.py          # 采样罐 24 V 脉冲执行
│   └── control_udp.py         # 夹爪 + 灯光 UDP2CAN 输出（0x2A4 帧封装）
├── camera/
│   └── realsense_camera.py    # RealSense相机接口
├── robot/
│   └── realman_robot.py       # 机械臂控制接口
├── gripper/
│   └── gripper.py             # 夹爪高层控制接口
├── vision/
│   ├── object_detection.py    # Detectron2物体检测
│   ├── qr_pose.py             # 二维码位姿检测
│   ├── train.py               # 模型训练脚本
│   └── train_hole_keypoint.py # 孔位关键点模型训练
├── scripts/
│   ├── run_mqtt_service.py    # 正式 MQTT 后端启动入口
│   ├── grasp_preview_app.py   # 操作员验证的二维码识别抓取管线
│   ├── mqtt_test_app.py       # 内部网页测试台（非生产入口）
│   └── auto_grasp.py          # 识别/逆解基础函数
├── examples/
│   └── mqtt_frontend_demo.py  # 命令行模拟前端
├── utils/
│   ├── coordinate_transform.py # 坐标转换工具
│   ├── qr_grasp.py            # 二维码配置与几何工具
│   └── rigid_transform.py     # 刚体变换
├── dataset/
│   └── custom_dataset.py      # 自定义数据集管理
├── tools/
│   └── label_tool.py          # 数据标注工具
├── docs/
│   ├── 交付文档_MQTT后端服务_v1.2.md
│   ├── qr_grasp.md
│   ├── MQTT接口通信协议_V0.3.md
│   └── MQTT接口通信协议（20261203新增）.pdf
├── tests/                     # 单元测试
├── main.py                    # 二维码/模型抓取入口
├── requirements.txt           # 原模型完整依赖
├── requirements-qr.txt        # 二维码及 MQTT 最低依赖
└── README.md                  # 工程说明（交付以 docs/交付文档为准）
```

### 各模块功能

#### config/system.json
唯一参数文件，按段组织全部可配置参数：`robot`、`camera`、`gripper`、`control_udp`、`sample_can`、`calibration`、`object`、`grasp`、`mode`、`manual_joint`、`health`、`detectron2`、`train`、`debug`、`hole_keypoint`、`hole_grasp`、`mqtt`。`config/config.py` 只负责加载与路径展开。

#### 系统状态判定（health 段）
```json
"health": {
  "required_devices": ["robot_arm", "camera"]
}
```
`required_devices` 可填 `robot_arm` / `camera` / `gripper`：列入的设备任一异常，`up/status` 的 `system_state` 报 `fault` 且 `health.required_ok=false`；未列入的设备异常只记录在 `device_errors` 中，不影响整体状态。`initialize` 的 `accepted` 也按该清单判定。

#### camera/realsense_camera.py
封装 RealSense D435 相机操作，提供：
- 相机初始化和参数配置
- 彩色图像和深度图像采集
- 像素坐标到相机坐标的转换

#### robot/realman_robot.py
实现 RealMan 机械臂控制接口：
- 基于 RealMan 官方 Python SDK 创建和释放机械臂连接
- `movej_p` 关节空间规划到位姿
- `movel` 直线运动
- `movej` 关节运动
- 阻塞式运动结果返回和当前位姿查询

#### gripper/gripper.py
实现末端夹爪高层控制接口，底层是 UDP2CAN 输出：
- `open()` / `close()` 发送 DATA0=`1` / `2`，按配置时长等待后补发 `3` 停止
- `stop()` 发送 DATA0=`3`
- `get_feedback()` 返回网关回传的最近一次 `0x3B7` 反馈（`local_port` 非 0 时）
- 报文收发在 `communication/control_udp.py`，灯光（DATA1）共用同一帧

#### vision/object_detection.py
基于 Detectron2 的物体检测模块：
- Mask R-CNN 模型加载和推理
- 支持自定义训练模型
- 目标物体检测和实例分割
- 物体位姿估计（位置和姿态）
- 检测结果可视化

#### vision/train.py
模型训练脚本：
- 自定义数据集注册
- Detectron2 训练流程封装
- 模型评估和推理测试

#### dataset/custom_dataset.py
自定义数据集管理：
- 数据集创建和管理
- COCO 格式转换
- 数据集完整性检查

#### tools/label_tool.py
数据标注工具：
- 相机图像采集
- Bounding box 标注
- 分割掩膜标注
- COCO 格式保存

#### utils/coordinate_transform.py
坐标转换工具：
- 像素坐标到相机坐标转换
- 相机坐标到机器人坐标转换
- 位姿变换和偏移计算
- 欧拉角与四元数转换

#### main.py
主程序，协调各模块完成抓取任务。

## 接口说明

### 机械臂控制接口

使用 RealMan 官方 Python SDK，项目内部仍通过 `RealManRobot` 适配类调用。笛卡尔位姿格式为 `[x, y, z, rx, ry, rz]`，位置单位为米，姿态单位为弧度。

#### movej_p（关节空间规划到目标位姿）
```python
robot.movej_p([0.30, 0.00, 0.40, 0.0, 0.0, 0.0], v=30, r=0)
```

参数说明：
- `pose`: 目标位姿 `[x, y, z, rx, ry, rz]`，位置单位为米，姿态单位为弧度
- `v`: 速度百分比（1-100）
- `r`: 交融半径百分比（0-100）
- `trajectory_connect`: 轨迹连接标志，默认0
- `block`: 是否阻塞等待运动完成，默认使用 `ROBOT_CONFIG["default_block"]`

#### movel（直线运动）
```python
robot.movel([0.30, 0.00, 0.35, 0.0, 0.0, 0.0], v=20, r=0)
```

#### movej（关节运动）
```python
robot.movej([0, -30, 60, 0, 45, 0], v=30, r=0)
```

`movej` 默认使用角度制。若输入为弧度，请将 `ROBOT_CONFIG["joint_unit"]` 设置为 `"rad"`。

### 夹爪控制接口

夹爪由 UDP2CAN 帧的 DATA0 驱动，高层接口保持 `open()` / `close()`：

```python
from gripper.gripper import create_gripper

gripper = create_gripper()
gripper.connect()
gripper.open()       # DATA0=1，等待 open_duration_s 后补发 DATA0=3
gripper.close()      # DATA0=2，等待 close_duration_s 后补发 DATA0=3
gripper.stop()       # 立即发送 DATA0=3
```

报文格式与收发逻辑见 `communication/control_udp.py`；灯光通过同一帧的 DATA1 下发。`set_angle`/角度跟随接口已移除。

## 坐标系统

### 相机坐标系
- X轴：向右
- Y轴：向下
- Z轴：向前（指向场景）

### 机器人坐标系
- X轴：向前
- Y轴：向左
- Z轴：向上

### 转换关系
通过 `camera_to_robot_transform` 变换矩阵实现坐标转换。

## 标定方法

二维码交付路径的手眼标定、二维码尺寸测量和抓取验证按 [docs/qr_grasp.md](docs/qr_grasp.md) 执行，结果写入 `config/qr_grasp.local.json`；抓取几何与速度常量位于 `scripts/grasp_preview_app.py`。

原模型路径（`--vision model`）使用 `CALIBRATION_CONFIG`：

### 手眼标定步骤

1. 打印标定板（如 8x6 棋盘格）
2. 控制机械臂移动到多个不同位置
3. 在每个位置采集标定板图像
4. 使用 OpenCV `cv2.calibrateHandEye` 计算变换矩阵
5. 将结果更新到 `CALIBRATION_CONFIG["camera_to_robot_transform"]`

### 快速标定方法

1. 在工作空间放置一个已知位置的标记点
2. 通过相机检测该点的像素坐标
3. 通过机械臂读取该点的机器人坐标
4. 计算变换矩阵

## 故障排除

MQTT/二维码服务的完整故障排查（Broker 连接、`initialize` 失败、`mode_mismatch`、`gripper_result=not_closed` 等）见 [交付文档_MQTT后端服务_v1.2.md](docs/交付文档_MQTT后端服务_v1.2.md) 第 10 节。


### 相机连接问题

**问题**：无法初始化相机
**解决方案**：
- 检查 USB 连接线是否插好
- 确保已安装 RealSense SDK
- 运行 `realsense-viewer` 验证相机是否正常
- 检查相机权限（Linux）：`sudo chmod 777 /dev/video*`

### 机械臂连接问题

**问题**：无法连接到机械臂
**解决方案**：
- 检查网络连接是否正常
- 确认机械臂控制器 IP 地址正确
- 检查防火墙设置，确保端口 8080 开放
- 使用 `ping` 测试网络连通性
- 确认已安装官方 SDK：`pip install Robotic_Arm`
- 确认 Python 版本不低于 3.9

### Detectron2 安装问题

**问题**：安装 Detectron2 失败
**解决方案**：
- 确保 PyTorch 版本与 Detectron2 兼容
- 升级 pip：`pip install --upgrade pip`
- 安装依赖：`pip install ninja opencv-python`
- 手动克隆并安装：
  ```bash
  git clone https://github.com/facebookresearch/detectron2.git
  cd detectron2
  pip install -e .
  ```

### GPU 内存不足

**问题**：CUDA out of memory
**解决方案**：
- 降低图像分辨率
- 使用 CPU 模式（设置 `device: "cpu"`）
- 关闭其他占用 GPU 资源的程序
- 减小 batch_size

### 训练相关问题

**问题**：训练时找不到数据集
**解决方案**：
- 确保 `dataset/train.json` 和 `dataset/val.json` 存在
- 检查图像路径是否正确
- 运行 `python -c "from dataset.custom_dataset import CustomDataset; CustomDataset().check_dataset_integrity()"` 检查数据集完整性

**问题**：训练 loss 不下降
**解决方案**：
- 增加训练数据量（建议至少 100 张）
- 调整学习率（尝试增大或减小）
- 检查标注质量
- 增加训练轮数

**问题**：模型评估 mAP 低
**解决方案**：
- 增加训练数据量和多样性
- 优化标注质量
- 调整模型参数
- 使用数据增强

### 物体检测失败

**问题**：无法检测到目标物体
**解决方案**：
- 降低置信度阈值（`confidence_threshold`）
- 确保目标物体在相机视野内
- 检查光照条件，避免过暗或过亮
- 确认自定义模型已正确训练和加载
- 增加训练数据

### 抓取位置不准确

**问题**：抓取位置偏移
**解决方案**：
- 重新进行手眼标定
- 检查相机内参是否准确
- 调整 `grip_offset_z` 参数
- 验证深度测量是否准确
- 优化物体检测精度

## 注意事项

1. **安全第一**：运行前确保工作空间内无人和障碍物；急停在任意模式下立即生效，急停或故障状态下禁止任何运动，需 `reset` 或重新 `initialize`
2. **正式启动参数**：生产环境必须使用 `--runtime hardware --vision qr --qr-config config/qr_grasp.local.json`
3. **单实例占用**：同一时间只运行一个占用 D435 相机的程序（`main.py`、预览脚本与 MQTT 服务不要并行）
4. **模式约束**：识别/抓取仅 `auto` 模式接受，手动关节与点动仅 `manual` 模式接受
5. **速度控制**：首次运行建议使用较低速度（手动速度上限默认 30%，抓取速度由 `grasp_preview_app.py` 常量固定为 8% / 6%）
6. **标定准确性**：手眼标定结果直接影响抓取精度
7. **环境光照**：保持稳定的光照条件
8. **网络稳定性**：确保与机械臂的网络连接稳定
9. **数据质量**：训练数据的质量直接影响模型检测精度
10. **标注规范**：标注时尽量准确，确保 bounding box 完整包围物体
11. **本地缓存**：`dataset/qr_observations/` 需可写；移动工位或更换罐子后需清理/重采缓存

## 技术支持

如遇到问题，请提供以下信息：
- 操作系统版本
- Python 版本
- 错误日志信息
- 硬件连接方式
- 训练数据量和标注情况

## 许可证

MIT License
