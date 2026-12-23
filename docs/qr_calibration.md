# 二维码标定流程

本文说明 `scripts/qr_calibrate.py` 的现场运行步骤。该向导用于 D435 末端相机、机械臂法兰、夹爪 TCP 和二维码抓取中心的标定。

向导只读取相机和机械臂位姿，不会自动移动机械臂，也不会自动发送夹爪开合指令。机械臂移动由操作员手动示教完成。

## 1. 运行前准备

开始前确认以下条件已经满足。

- D435 已连接，且没有被其他预览、MQTT 服务或标定程序占用
- 机械臂已连接，`config/system.json` 中的机械臂地址正确
- 二维码内容与罐型名称一致，例如 `CAN_A` 或 `CAN_B`
- 罐子和二维码可以在手眼标定阶段保持固定
- 已准备卡尺和直尺
- 夹爪可以手动移动到正确的孔位抓取姿态

如果 D435 无法启动，向导会在相机初始化阶段退出。应先解决 `pipeline.start()` 或 USB/UVC 问题，再进行标定。

## 2. 启动命令

在 Jetson 上进入项目根目录后运行：

```bash
cd /home/nvidia/xby_grasp-main
python3 scripts/qr_calibrate.py \
  --config config/qr_grasp.local.json \
  --payload CAN_A
```

标定 B 罐时使用：

```bash
python3 scripts/qr_calibrate.py \
  --config config/qr_grasp.local.json \
  --payload CAN_B
```

`--payload` 指当前标定的罐型。省略时，程序读取 `grasp_runtime.target_id`，没有该配置时默认使用 `CAN_A`。

如果默认的 `config/qr_grasp.local.json` 不存在，程序会从 `config/qr_grasp.example.json` 复制一份作为起点。自定义配置路径必须已经存在。

开始前建议备份现场配置文件，因为标定过程会直接写入配置。

## 3. 第一步输入二维码尺寸

程序提示输入二维码码区边长时，用卡尺测量**黑色码区的外边长**，单位为毫米。四周白边不计入尺寸。

例如，黑色码区实测为 `21.72 mm`，输入：

```text
21.72
```

程序会转换为米并保存到：

```json
"cans": {
  "CAN_A": {
    "marker_size_m": 0.02172,
    "size_verified": true
  }
}
```

允许的尺寸范围是大于 0 且不超过 30 mm。二维码尺寸发生变化时，程序会清除已有的手眼外参和各罐型抓取示教，并关闭 `motion.enabled`。

## 4. 第二步输入 TCP 距离

程序提示输入法兰到夹爪闭合中心的距离时，用直尺测量：

```text
法兰安装面 → 夹爪闭合后两侧孔位的实际夹持中心
```

单位为毫米。夹爪的闭合长度 250 mm 不能直接代替该数值，除非测量终点正好是孔位中心。

该步骤更新：

```json
"T_flange_tcp": [
  [1, 0, 0, x],
  [0, 1, 0, y],
  [0, 0, 1, z],
  [0, 0, 0, 1]
]
```

其中 `z` 写入实测距离除以 1000 后的米值，原有旋转和 X/Y 偏移会保留。

`T_sdk_tcp` 表示机械臂控制器当前活动工具，需要事先和控制器工具设置匹配。向导不会自动估计该矩阵。

## 5. 第三步手眼标定

### 5.1 摆放要求

- 固定罐子和二维码
- 只移动机械臂末端相机
- 使用同一个二维码完成全部采样
- 让二维码在每个姿态下完整、清晰地出现在图像中
- 采样距离建议在 0.3～0.6 m
- 姿态需要绕至少两个不同轴旋转
- 建议采集 9 个姿态，至少采集 6 个姿态

### 5.2 采集按键

相机窗口打开后，程序会显示二维码检测结果。

- `S` 或回车键保存当前姿态
- `D` 结束当前采集并开始计算
- `Q`、`Esc` 取消本轮标定

每次按 `S` 前松开机械臂拨杆，等待机械臂停稳。程序会在取帧前后读取机械臂位姿，并拒绝以下情况：

- 位移超过 0.5 mm
- 旋转超过 0.2°
- 二维码位姿无效
- 二维码尺寸与当前配置不一致
- 观测帧的坐标系与配置不一致

### 5.3 计算结果

程序使用每组机械臂位姿和二维码位姿，通过 OpenCV Park 手眼标定算法计算：

```text
T_flange_camera
```

它表示相机相对于机械臂法兰的安装外参。程序还会把所有样本换算到机械臂基座系，检查二维码是否保持固定。计算要求最大位置差不超过 5 mm，最大角度差不超过 2°。

观测文件保存到：

```text
dataset/qr_observations/calib_YYYYMMDD_HHMMSS/
```

每个 `observation_XX.json` 包含二维码位姿、机械臂位姿、二维码尺寸、相机内参和深度比例。

手眼标定成功后，程序会关闭 `motion.enabled`，并清空所有罐型的 `T_marker_tcp`、`T_center_tcp` 和 `calibrated` 状态。原因是手眼外参变化会影响此前的抓取示教。

## 6. 第四步抓取示教

手眼标定完成后，程序进入当前罐型的抓取示教。

用拨杆把夹爪移动到真实抓取位置，满足以下方向关系：

- 夹爪指尖对准罐子左右两侧孔位
- 夹爪闭合方向平行于二维码 X 轴
- 夹爪沿二维码 Z 轴方向接近罐子
- 夹爪处于实际抓取时的姿态
- 二维码仍然处在相机视野内

机械臂停稳后按一次 `S`。抓取示教只采集一帧，随后读取当前机械臂 TCP 位姿并计算：

```text
T_center_tcp
```

默认抓取中心相对于二维码中心的偏移为：

```json
"grasp_center_offset_marker_m": [-0.05, 0.0, 0.0]
```

这表示沿二维码自身 X 轴负方向 50 mm。A 罐和 B 罐的二维码到孔位距离不同时，应分别设置各自的偏移并分别示教。

抓取示教记录保存到：

```text
dataset/qr_observations/teach_YYYYMMDD_HHMMSS/
```

配置中会写入当前罐型的 `T_center_tcp`，清除 `T_marker_tcp`，并将当前罐型标记为 `calibrated=true`。

## 7. 第五步运动开关

示教完成后，程序询问是否开启 `motion.enabled`。

- 输入 `y`，写入 `"motion.enabled": true`
- 输入 `N` 或直接回车，保持关闭

该步骤只修改配置开关，不会自动移动机械臂，也不会自动闭合夹爪。首次使用建议保持关闭，先通过识别预览和离线规划检查结果。

## 8. 两种罐型的标定建议

两个罐型共用一套手眼外参：

```text
T_flange_camera
```

两个罐型分别保存自己的：

- `marker_size_m`
- `grasp_center_offset_marker_m`
- `T_center_tcp`
- `calibrated`

完整向导每次都会重新执行手眼标定。对第二种罐型重新运行完整向导时，手眼标定成功会清除第一种罐型的抓取示教。因此，完成一次手眼标定后，建议使用 `scripts/qr_tool.py` 的分步命令为另一个罐型单独采集和示教。

可用的分步命令如下：

```bash
# 修改二维码尺寸
python3 scripts/qr_tool.py \
  --config config/qr_grasp.local.json \
  set-size --payload CAN_B --symbol-size-mm 21.72 \
  --output-config config/qr_grasp.local.json

# 预览并保存二维码观测
python3 scripts/qr_tool.py \
  --config config/qr_grasp.local.json \
  preview --robot --payload CAN_B

# 读取正确抓取位的机械臂位姿
python3 scripts/qr_tool.py \
  --config config/qr_grasp.local.json \
  read-pose --output dataset/qr_observations/CAN_B_tcp.json

# 根据观测和示教位姿写入 CAN_B 抓取参数
python3 scripts/qr_tool.py \
  --config config/qr_grasp.local.json \
  teach --payload CAN_B \
  --observation dataset/qr_observations/观测文件.json \
  --target-pose dataset/qr_observations/CAN_B_tcp.json \
  --output-config config/qr_grasp.local.json
```

## 9. 标定完成后的检查

检查 `config/qr_grasp.local.json`：

- `T_flange_camera` 已有 4×4 有限矩阵
- 当前罐型 `size_verified` 为 `true`
- 当前罐型 `calibrated` 为 `true`
- 当前罐型 `T_center_tcp` 已写入
- `T_sdk_tcp` 与机械臂控制器当前活动工具一致
- `motion.enabled` 按现场测试阶段设置

检查终端输出。如果抓取位姿校验显示未通过，应先检查二维码到孔位的偏移、夹爪方向和示教姿态，再开启运动功能。

## 10. 当前实现中的注意事项

抓取示教的规划校验失败时，当前脚本仍会保存示教参数并将当前罐型标记为已标定。因此，“抓取位姿校验未通过”时不要直接执行实机抓取，应先修正示教或配置。

网页 MQTT 抓取路径目前使用 `grasp_preview_app.solve_target()` 的固定抓取几何，尚未完全读取每个罐型的 `T_center_tcp`。标定向导生成的参数应先通过预览和离线规划验证，确认执行路径已经接入分罐型示教后再进行实机抓取。

