# 机械臂视觉抓取工程

基于 Detectron2 深度学习目标检测的机械臂视觉抓取系统，使用 RealSense D435 深度相机进行物体识别，通过 RealMan 机械臂控制接口和夹爪接口实现物体抓取。

## 项目概述

本工程实现以下功能：
- 使用 RealSense D435 相机采集彩色图像和深度图像
- 使用 Detectron2 Mask R-CNN 模型进行物体检测和实例分割
- 通过深度信息计算物体的三维坐标
- 基于检测结果估计物体位姿
- 控制 RealMan 机械臂执行抓取动作
- 使用夹爪接口控制末端夹爪

## 硬件要求

| 设备 | 型号 | 说明 |
|------|------|------|
| 机械臂 | RealMan 系列 | 支持 JSON 通信协议 |
| 相机 | Intel RealSense D435 | 深度相机 |
| 夹爪 | RealMan 末端夹爪 | 支持 hand_follow_angle 接口 |
| 控制器 | PC | Windows/Linux，建议配置 GPU |

## 软件环境

### 操作系统
- Windows 10/11 或 Ubuntu 18.04+

### Python 版本
- Python 3.8 ~ 3.11

### 依赖库
```
numpy==1.26.4
opencv-python==4.9.0.80
pyrealsense2==2.55.1.56
scipy==1.12.0
torch==2.1.0
torchvision==0.16.0
detectron2@git+https://github.com/facebookresearch/detectron2.git@v0.6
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

### 6. 安装 pyrealsense2

```bash
pip install pyrealsense2
```

## 配置说明

### 配置文件路径
`config/config.py`

### 主要配置项

#### 机器人配置
```python
ROBOT_CONFIG = {
    "host": "192.168.1.10",      # 机械臂控制器IP地址
    "port": 8080,                 # 通信端口
    "timeout": 10,                # 通信超时时间（秒）
    "default_speed": 30,          # 默认运动速度（0-100）
    "default_blend_radius": 0,    # 默认交融半径（0-100）
}
```

#### 相机配置
```python
CAMERA_CONFIG = {
    "width": 848,                 # 图像宽度
    "height": 480,                # 图像高度
    "fps": 30,                    # 帧率
    "colorizer_scheme": 9,        # 深度图着色方案
    "min_distance": 0.2,          # 最小检测距离（米）
    "max_distance": 1.73,         # 最大检测距离（米）
    "preset": "HighDensity",      # 预设配置
}
```

#### 夹爪配置
```python
GRIPPER_CONFIG = {
    "open_angle": 0,              # 张开角度（0.01度）
    "close_angle": 5000,          # 闭合角度（0.01度）
    "default_speed": 50,          # 默认速度
}
```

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
    "model_name": "COCO-InstanceSegmentation/mask_rcnn_R_50_FPN_3x.yaml",
    "confidence_threshold": 0.7,   # 置信度阈值
    "target_class": "bottle",      # 目标类别名称
    "target_class_id": 39,         # 目标类别ID（COCO数据集）
    "device": "cuda",              # 运行设备（cuda/cpu）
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

### 3. 操作流程

程序启动后会自动执行以下流程：

1. **初始化相机** - 启动 RealSense 相机并配置参数
2. **初始化检测器** - 加载 Detectron2 模型
3. **连接机器人** - 建立与机械臂控制器的 TCP 连接
4. **连接夹爪** - 建立与末端夹爪的通信
5. **物体检测** - 实时检测目标物体
6. **位姿估计** - 根据检测结果计算物体位姿
7. **坐标转换** - 将像素坐标转换为机器人坐标
8. **抓取执行** - 控制机械臂执行抓取动作
9. **释放物体** - 按 Enter 键释放物体，按 ESC 键退出

### 4. 抓取流程详解

```
1. Open Gripper          - 张开夹爪
2. Move to Approach      - 移动到抓取前位置（目标上方15cm）
3. Move to Grasp         - 移动到抓取位置（目标中心）
4. Close Gripper         - 闭合夹爪抓取物体
5. Lift Object           - 抬起物体
6. Release Object        - 释放物体
7. Return to Home        - 返回初始位置
```

## 代码结构

```
lora_grasp/
├── config/
│   └── config.py              # 配置文件
├── camera/
│   └── realsense_camera.py    # RealSense相机接口
├── robot/
│   └── realman_robot.py       # 机械臂控制接口
├── gripper/
│   └── gripper.py             # 夹爪控制接口
├── vision/
│   └── object_detection.py    # Detectron2物体检测
├── utils/
│   └── coordinate_transform.py # 坐标转换工具
├── main.py                    # 主程序
├── requirements.txt           # 依赖列表
└── README.md                  # 部署文档
```

### 各模块功能

#### config/config.py
管理所有配置参数，包括机器人、相机、夹爪、标定、物体尺寸、检测模型等配置。

#### camera/realsense_camera.py
封装 RealSense D435 相机操作，提供：
- 相机初始化和参数配置
- 彩色图像和深度图像采集
- 像素坐标到相机坐标的转换

#### robot/realman_robot.py
实现 RealMan 机械臂控制接口：
- TCP socket 通信连接
- `movej_p` 关节空间规划到位姿
- `movel` 直线运动
- `movej` 关节运动
- 轨迹完成等待机制

#### gripper/gripper.py
实现末端夹爪控制接口：
- `hand_follow_angle` 角度跟随控制
- 夹爪张开/闭合操作
- 末端设备状态查询

#### vision/object_detection.py
基于 Detectron2 的物体检测模块：
- Mask R-CNN 模型加载和推理
- 目标物体检测和实例分割
- 物体位姿估计（位置和姿态）
- 检测结果可视化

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

使用 RealMan 机器人 JSON 协议，主要指令：

#### movej_p（关节空间规划到目标位姿）
```json
{"command":"movej_p","pose":[100000,200000,30000,400,500,600],"v":50,"r":0,"trajectory_connect":0}
```

参数说明：
- `pose`: 目标位姿 [x, y, z, rx, ry, rz]，单位：0.001mm 和 0.001rad
- `v`: 速度百分比（1-100）
- `r`: 交融半径百分比（0-100）

#### movel（直线运动）
```json
{"command":"movel","pose":[100000,200000,30000,400,500,600],"v":50,"r":0,"trajectory_connect":0}
```

### 夹爪控制接口

#### hand_follow_angle（角度跟随控制）
```json
{"command":"hand_follow_angle","hand_angle":[1000,1000,2000,3000,4000,5000]}
```

参数说明：
- `hand_angle`: 各自由度角度数组，单位：0.01度
- 二指夹爪：1个自由度
- 灵巧手：6个自由度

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

### 物体检测失败

**问题**：无法检测到目标物体
**解决方案**：
- 降低置信度阈值（`confidence_threshold`）
- 确保目标物体在相机视野内
- 检查光照条件，避免过暗或过亮
- 确认目标类别 ID 正确（当前为 bottle，ID=39）

### 抓取位置不准确

**问题**：抓取位置偏移
**解决方案**：
- 重新进行手眼标定
- 检查相机内参是否准确
- 调整 `grip_offset_z` 参数
- 验证深度测量是否准确

## 注意事项

1. **安全第一**：运行前确保工作空间内无人和障碍物
2. **速度控制**：首次运行建议使用较低速度（20-30%）
3. **标定准确性**：手眼标定结果直接影响抓取精度
4. **环境光照**：保持稳定的光照条件
5. **网络稳定性**：确保与机械臂的网络连接稳定

## 技术支持

如遇到问题，请提供以下信息：
- 操作系统版本
- Python 版本
- 错误日志信息
- 硬件连接方式

## 许可证

MIT License