# 正面二维码定位、双罐型侧孔抓取

适用条件：D435 固定在机械臂末端；两种罐子的孔距和夹爪相同；二维码贴在罐子右侧支架的外平面，抓取时夹爪两端的夹持板/销与罐体左右支架的凹槽嵌合。系统通过普通二维码的四角估计位姿，按码内容选择罐型，使用该罐型独立标定的“二维码 → 目标夹爪 TCP”变换计算抓取位置，在线不检测侧孔。

## 当前状态

已提供二维码生成、相机预览、观测保存、手眼标定、分罐型示教、离线位姿规划和 MQTT 抓取实现。示例配置中的真实标定、接近方向、提升方向和工作空间均留空，`motion.enabled=false`。当前可直接进行识别预览；实际运动需补齐实测参数。离线测试使用模拟机械臂，不代表实机精度验证。

## 1. 打印和贴码

| 罐型 | 二维码内容 | PNG | 带物理尺寸的 SVG |
|---|---|---|---|
| A | `CAN_A` | [can_1.png](../assets/qr/can_1.png) | [can_1.svg](../assets/qr/can_1.svg) |
| B | `CAN_B` | [can_2.png](../assets/qr/can_2.png) | [can_2.svg](../assets/qr/can_2.svg) |

使用 [打印页](../assets/qr/print.html) 打印，选“实际大小 / 100%”，关闭适合页面。每张完整白底方块为 **30×30 mm**，已包含四周各 4 个模块的白边。H 级纠错的码区是 21×21 个模块；完整方块为 29×29 个模块，所以码区理论边长约 **21.724 mm**。PnP 的 `marker_size_m` 指码区外边长，不含白边，不能填 30 mm。打印后用尺或卡尺测量，记录实际值。

同一罐型贴码位置和朝向必须一致，可用定位模板；平整粘贴，避免曲面、反光膜和皱折。当前实物的二维码贴在右侧黑色支架外侧面，贴码前应擦净支架表面并避开转轴、螺钉和凹槽边缘，保证整张标签平整贴合。相同内容的码不可在一次识别中重复出现。A、B 罐可同时出现，但任务必须指定 `target_id`；未指定时只接受唯一的已配置目标。

30 mm 标签能否达到孔位插入所需精度，要在实际距离、光照和装配误差下测试。预览默认使用 1280×720 彩色图；至少保证码区每条边达到配置的 45 像素，建议更清晰。先在约 25–35 cm、正对相机的范围试识别，再按预览结果调整。接近位姿也必须仍能看清二维码，才能完成第二次定位。

如需重新生成，选一个不存在的新输出目录，避免覆盖已打印的标定标签：

```powershell
python scripts/qr_tool.py generate --output-dir assets/qr_new --print-side-mm 30
```

## 2. 环境和识别预览

二维码路径需要 OpenCV、NumPy 和 RealSense 库；MQTT 抓取另外需要 paho-mqtt 和机械臂官方 SDK，完整安装：

```powershell
pip install -r requirements-qr.txt
python main.py
```

本机相机/SDK 依赖已安装到 `.pydeps_cam`，用启动器运行（可自动加载该目录）：

```powershell
# 实时预览，移动机械臂把二维码对到画面中间
& 'C:\Users\lamont\Pictures\python-runtime\python.exe' -B scripts\preview_camera.py --qr-config config\qr_grasp.local.json

# 单次识别
& 'C:\Users\lamont\Pictures\python-runtime\python.exe' -B scripts\run_grasp_once_camera.py --qr-config config\qr_grasp.local.json --target-id CAN_A --recognize-only
```

如果使用其他 Python 环境，安装 `requirements-qr.txt` 后可直接运行 `scripts/run_grasp_once.py`。

`main.py` 默认只打开二维码相机预览。绿色框表示该帧位姿有效，橙色框附带拒绝原因。S/s 保存彩色图、原始对齐深度和 `observation.json`；保存失败会在终端显示原因，Q/ESC 退出。保存位置为 `dataset/qr_observations/时间戳/`，支持中文路径。

识别成功时，窗口和终端实时显示 `X/Y/Z`（米）、`Range`（相机光心到二维码中心的直线距离）及 `RPY`（角度）。相机光学坐标 X 向右、Y 向下、Z 向前；`distance_m` 保留原来的光轴深度 Z，`range_m` 为直线距离，`T_camera_marker` 为完整位姿。位置按实际二维码尺寸计算，打印尺寸未确认时只能做初步测试。

支持 D435 返回的 `inverse_brown_conrady` 彩色畸变模型，使用 RealSense SDK 将二维码四角转换到无畸变像素后进行 PnP；深度核对仍取原始对齐图中的位置。离线内参 JSON 应保留 `distortion_model`，不能把该模型系数当普通 OpenCV Brown 系数使用。此模型的重投影误差单位为无畸变图上的像素。部分固件不提供 Min/Max Distance 选项，对应提示不影响预览启动。

### 远距离/小二维码

实测在二维码约 60 px、距离约 0.5 m 时可稳定识别，重投影误差约 0.3 px，深度误差约 2 mm。相关设置：

- `camera.color_size` 设为 `[1920, 1080]`，同样视场下二维码像素数约为 720p 的 1.5 倍
- 安装 `zxing-cpp` 作为 OpenCV 解码失败时的后备解码器；40 px 的 CAN_A 也能解出
- `detector.min_edge_px` 从 45 降到 28，允许更小二维码进入位姿估计
- `detector.max_depth_error_m` 放宽到 0.04，适配小二维码的 PnP 深度波动

如果还要更远或更稳，优先按顺序考虑：

1. 把标签打印到 40～50 mm（支架允许时最有效）
2. 识别时临时靠近到 0.3 m，算完抓取位姿后再退到实际抓取距离
3. 增加 `stable_frame_count`，用多帧一致性过滤单帧抖动
4. 改善光照和正对角度，避免反光

```powershell
python scripts/qr_tool.py preview --payload CAN_A
python scripts/qr_tool.py preview --image assets/qr/can_1.png
```

离线图片无相机内参时只解码；加 `--intrinsics color_calibration.json` 可估计位姿。内参 JSON 使用观测文件中 `color_calibration` 的结构：`width`、`height`、`camera_matrix`、`distortion_coefficients`。分辨率必须与输入图像一致。

## 3. 标定文件与坐标约定

`config/qr_grasp.example.json` 现已包含出厂标定（`CAN_A`）且 `motion.enabled=true`，可直接用于识别/抓取测试；重新标定时复制为本地文件，实测文件默认不提交到 Git：

```powershell
Copy-Item config/qr_grasp.example.json config/qr_grasp.local.json
```

`--config` 是全局参数，要写在子命令之前。以下命令中的 `<...>` 均需替换为实测值或实际文件路径。

```text
python scripts/qr_tool.py --config config/qr_grasp.local.json set-size --payload CAN_A --symbol-size-mm <A码区实测边长毫米> --output-config config/qr_grasp.local.json
python scripts/qr_tool.py --config config/qr_grasp.local.json set-size --payload CAN_B --symbol-size-mm <B码区实测边长毫米> --output-config config/qr_grasp.local.json
```

变换 `T_A_B` 把 B 系坐标变到 A 系，均为 4×4 齐次矩阵，平移单位米。机器人六维位姿为 `[x,y,z,roll,pitch,yaw]`，米、弧度，旋转为 `Rz(yaw) @ Ry(pitch) @ Rx(roll)`。二维码原点是码区中心；按二维码自身正常读取的方向，X 向右，Y 向下，Z 指向标签内部。二维码在画面中旋转时仍保持此固连坐标系。

| 配置 | 含义 | 来源 |
|---|---|---|
| `T_flange_tcp` | 夹爪抓取 TCP 在法兰系下的位姿 | 夹爪 TCP 标定 |
| `T_sdk_tcp` | 控制器当前活动工具在法兰系下的位姿 | 示教器工具坐标系；`Arm_Tip` 零偏置时为单位阵 |
| `T_flange_camera` | D435 彩色光学坐标系在法兰系下的位姿 | 末端手眼标定 |
| 每罐型 `T_center_tcp` | 抓取中心坐标系到 TCP 的位姿，抓取中心固定在二维码 X 轴负方向 50 mm | 分罐型示教 |
| 每罐型 `grasp_center_offset_marker_m` | 二维码坐标系到抓取中心的偏移，默认 `[-0.05, 0, 0]` 米 | 按实际罐体结构复核 |
| 每罐型 `approach_offset_marker_m` | 从抓取 TCP 沿二维码 Z 轴的外侧预抓取偏移 | 现场确定距离，必须为 `[0, 0, 负值]` |
| 每罐型 `approach_offset_tcp_m` | 旧配置兼容字段，沿 TCP 轴偏移 | 使用新配置时优先填写二维码坐标系偏移 |
| 每罐型 `lift_offset_base_m` | 夹紧后沿基座系移动的向量 | 现场确定提升方向和距离 |
| `workspace_min_m/max_m` | TCP 允许位置的基座坐标边界 | 现场测量 |

公式：

```text
T_base_marker = T_base_tcp_current × inverse(T_flange_tcp)
                × T_flange_camera × T_camera_marker
T_base_center = T_base_marker × translate([-0.05, 0, 0])
T_base_tcp_target = T_base_center × T_center_tcp[CAN_A 或 CAN_B]
```

RealMan 的活动工作坐标系应设为基座系。若控制器活动工具是 `Arm_Tip`（零偏置），`T_sdk_tcp` 必须填单位阵；若已把工具坐标系设成夹爪 TCP，则填 `T_flange_tcp`。`robot_pose_frame` 默认 `tcp`，表示读取夹爪 TCP；设为 `flange` 表示读取法兰。相机外参必须对应彩色光学系。更换 TCP、相机安装位置、工具坐标系、工作系或标签位置后应重新标定。

CAD 装配文件中的模型为 RML63-B-V 机械臂、CYBot-01-JXZ-01 机械爪模块和 D435i 相机。CAD 的零件原点/装配原点不是控制用的 TCP，`T_flange_tcp` 必须定义在两侧夹持板与罐体支架凹槽的嵌合中心，并按第 5 节示教读取；`T_flange_camera` 应以 D435 彩色光学系为准，用第 4 节手眼标定求解。不要直接把 STEP 中某个零件的原点当作 TCP 或相机光心。

### 3.1 一体化标定向导（推荐给现场客户）

`scripts/qr_calibrate.py` 把「量尺寸 → 手眼 → 抓取示教 → 开启抓取」串成一次交互流程，全程只读取机械臂位姿，不会自动运动（移动机械臂用 `grasp_preview_app.py` 或 MQTT 手动点动）：

```powershell
python scripts\qr_calibrate.py --config config\qr_grasp.local.json --payload CAN_A
```

步骤与需要手动测量的数据：

1. **码区边长**：用卡尺量二维码黑色码区外边长（mm），回车使用当前值；修改尺寸会作废旧的手眼标定；
2. **TCP 距离**：用直尺量法兰面到夹爪闭合中心的距离（mm），写入 `T_flange_tcp` 的 Z；
3. **手眼标定**：把二维码和罐子固定，手动拨杆摆 6~9 个不同姿态（距离 0.3~0.6 m、绕至少两个轴旋转），每个姿态停稳后按 `S`，按 `D` 结束后自动解算并校验一致性（>5 mm 或 >2° 会提示重采）；
4. **抓取示教**：手动把夹爪摆到正确抓取位（指尖对准罐子两侧孔位、闭合方向与二维码 X 轴平行、沿二维码 Z 轴正对罐心），按 `S` 自动计算 `T_center_tcp` 并做一次抓取位姿校验；
5. **开启抓取**：按提示决定是否把 `motion.enabled` 置为 `true`。

标定结果写入 `config/qr_grasp.local.json`（不存在时自动从 `config/qr_grasp.example.json` 复制一份作为起点）。完成后建议先做接近校验：把 `grasp_runtime.stop_short_m` 设为 `0.30` 跑一次抓取，确认夹爪正对罐子后再改回 `0.0`。

## 4. 提供手眼数据，或用观测求解

已有数据时，把实测的 `T_flange_tcp`、`T_flange_camera` 填入本地配置，确认方向和单位，并填写可追溯的 `calibration_version`。示例中的 `null` 不能当作零位姿。

也可先填入已标定的 `T_flange_tcp`，再用工具求手眼：保持同一张二维码和罐子完全静止，人工移动机械臂从至少 6 个位置观察，绕至少两个独立轴改变姿态。每个位置停稳后按 S 保存，建议采集 10–15 组，码的实测尺寸必须先设置。

```powershell
python scripts/qr_tool.py --config config/qr_grasp.local.json preview --robot --payload CAN_A
```

`--robot` 只连接和读取位姿，不主动运动。机械臂地址等由 `config/config.py` 的 `ROBOT_CONFIG` 设置。上述界面由操作员使用示教器变换观察位置。

```text
python scripts/qr_tool.py --config config/qr_grasp.local.json handeye --observations <观测1.json> <观测2.json> <观测3.json> <观测4.json> <观测5.json> <观测6.json> --output-config config/qr_grasp.local.json
```

工具检查姿态多样性及各样本反推固定目标的一致性（默认 5 mm / 2°）。该检查只能筛除部分错误，需再用未参与求解的位置验证定位误差。重新求手眼会使两种罐子的抓取示教失效，并关闭运动。更改已经用于标定的二维码尺寸，也会清除手眼和抓取标定；应按尺寸 → 手眼 → 示教的顺序操作。

## 5. A、B 罐分别示教抓取位姿

以下对 A 罐执行一次，再对 B 罐重复。整个过程保持罐子固定，机械臂可移动。

1. 使用本地配置运行上面的 `preview --robot --payload CAN_A`，在可清晰看到右侧支架码的位置停稳，按 S 保存观测，然后退出预览。
2. 用示教器低速把夹爪两端的夹持板/销嵌入罐体左右支架的凹槽，确认机械结构完全嵌合、没有顶住或倾斜后，保持该姿态读取目标 TCP 位姿。二维码在支架侧面的安装方式不会改变这套标定流程，但必须保证每次贴码位置和朝向一致。
3. 读取这个目标 TCP 位姿；脚本只读，不发运动指令。`read-pose` 会按 `T_sdk_tcp` 和 `T_flange_tcp` 把控制器当前活动工具（本机为 `Arm_Tip` 零偏置）换算成夹爪抓取 TCP，保存的是 `T_marker_tcp` 所需的 TCP 位姿，而不是法兰位姿。

```powershell
python scripts/qr_tool.py read-pose --output dataset/qr_observations/target_a.json
```

4. 将同一个静止罐子的观察位姿与目标抓取 TCP 对应起来。示教器中的 TCP 应位于二维码 X 轴负方向 50 mm 的抓取中心，并让夹爪沿二维码 Z 轴正方向进入罐体。程序把示教结果保存为 `T_center_tcp`，不会再次叠加 50 mm：

```text
python scripts/qr_tool.py --config config/qr_grasp.local.json teach --payload CAN_A --observation <步骤1保存的observation.json> --target-pose dataset/qr_observations/target_a.json --output-config config/qr_grasp.local.json
```

5. B 罐使用 `CAN_B` 和 `target_b.json`，保存其独立的 `T_center_tcp`。相同孔距不代表两个罐型可以共用罐体到二维码的姿态关系。
6. 填写两种罐子的接近向量、提升向量和实际工作空间；先保持运动关闭，用记录的数据查看预测位姿：

接近方向可以二选一填写：直接给 `approach_offset_tcp_m`（TCP 系），或在罐型里填 `approach_axis_marker`（二维码系单位轴，例如 `[1,0,0]` 表示从二维码向右退出）和 `approach_distance_m`（米，至少 5 mm）。后者更适合当前“码贴在右侧支架、夹爪沿两支架连线进入”的安装方式。`lift_offset_base_m` 仍必须按现场提升方向填写。

```text
python scripts/qr_tool.py --config config/qr_grasp.local.json plan --observation <observation.json> --output dataset/qr_observations/plan_a.json
```

`plan` 不连接机械臂、不发运动，可在 `motion.enabled=false` 时运行。输出 `pre_grasp_pose`、`grasp_pose`、`lift_pose`，单位米和弧度。观测必须来自当前尺寸、同一活动 TCP 和安装状态。真正执行时会重新拍摄，不使用旧观测直接驱动机械臂。

## 6. MQTT 识别与抓取

在 Broker、机器人和夹爪网关配置完成后启动；不要同时运行另一个占用 D435 的预览或采集程序：

```powershell
python scripts/run_mqtt_service.py --runtime hardware --vision qr --qr-config config/qr_grasp.local.json
python examples/mqtt_frontend_demo.py --task initialize
python examples/mqtt_frontend_demo.py --task set_auto
python examples/mqtt_frontend_demo.py --task recognize --target-id CAN_A
```

识别无需完整运动标定；标定未提供时返回 `camera_color` 系的二维码位姿，不能将它当作机械臂 TCP 位姿使用。单独预览不需要连接机械臂，MQTT 硬件识别服务要求相机和机械臂就绪。夹爪离线时仍可识别。

确认实测标定和位姿规划后，在本地配置显式设 `motion.enabled=true`，重启服务并重新 initialize，再发送：

```powershell
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_A
python examples/mqtt_frontend_demo.py --task grasp --target-id CAN_B
```

二维码后端复用既有 `recognize`、`grasp` MQTT 主题，`target_id` 是码内容。示例请求里原模型的 `grasp` 参数不覆盖二维码配置；速度、偏移和工作空间由本地 QR 配置决定。服务默认仍为 `--runtime mock`，只有显式选择 `hardware` 才会连接设备。

执行顺序：稳定识别同一二维码 → 计算 X 轴负 50 mm 的抓取中心 → 张爪 → 沿二维码 Z 轴外侧接近 → 停稳并再次识别 → 限制二次修正幅度 → 修正接近点 → 沿二维码 Z 轴正方向直线到达抓取 TCP → 闭爪 → 提升。侧孔销的插入由实际夹爪闭合机构完成，需确保示教和夹爪行程与此一致；若需要独立插销动作，需另接执行器流程。

配置中的夹爪长度是开合状态下的实际工具长度，默认开合长度分别为 0.30 m 和 0.25 m，并在抓取计划中输出。TCP 标定已经包含工具安装关系，长度参数用于配置校验和现场检查，预抓取距离请在 `approach_offset_marker_m` 中按实测填写。示例默认要求 RealMan SDK 提供逆解结果，程序会在每个直线分段运动前检查二关节角度，超过 94°（95°上限预留 1°裕量）就拒绝运动。SDK 没有可用逆解接口时，任务返回 `joint_2_prediction_unavailable`，避免用未知关节路径发送抓取动作。

支持 stop、emergency_stop、task cancel 和超时停止。中止后不续接旧轨迹，需 reset 后提交新的任务；停止失败则进入 fault，需重新检查和 initialize。MQTT 自动任务在后台执行，控制消息可在阻塞运动时被处理。同一服务进程缓存最近 100 个任务结果，重复 task_id 不重做抓取；重启会清除缓存，前端应使用新的唯一 task_id，不重放旧运动请求。

运动仅检查配置的 TCP 位置边界、单段位移、旋转及到位误差，不做机械臂全连杆碰撞规划。夹爪指令的应答只表示 UDP 报文已发出，结果保留 `grasp_verified=null`，实际抓牢需后续加夹爪反馈或提起后的检测。完成提升后保持夹爪状态，后续放置动作由上层任务安排。

### 6.1 手动关节与点动

`down/manual/joint/request` 下发六个关节的绝对目标角（`joints`、`joint_unit` 默认 `deg`、`speed_percent` 1~30、`blend_radius_percent` 0~100）。请求不带 `joints` 时，服务端读取 `config/system.json` 的 `manual_joint` 段（`{"target_joints_deg": [...], "speed_percent": 10, "blend_radius_percent": 0}`），每次请求都会重新读文件，运行中改完即时生效；文件缺失/格式错误返回 `target_file_missing`、`target_file_invalid`、`target_file_error`，响应里的 `target_source` 标明目标来自 `request` 还是 `file`。该接口在后台线程执行阻塞 `movej`，`up/manual/joint/response` 立即返回 `accepted`/`robot_result=accepted`，实际完成或失败通过 `up/event` 的 `manual_motion_completed` 通知（`status` 为 `completed`/`failed`）。它与拨杆点动是两条独立链路：下发目标角会先停掉正在运行的点动；绝对运动执行中收到点动会立即中止该运动并把控制权交给拨杆。

`down/manual/joint/jog/request` 是拨杆点动：仅 `manual` 模式接受。`directions` 长度固定为 6，取值 `increase/hold/decrease`，对应关节 1~6 的拨杆位置：朝上角度增大、朝下角度减小、居中保持；拨杆全部回中（全 `hold`）时立即停止。每个关节角速度 = `manual_jog_deg_per_s_per_percent × speed_percent`，默认 `0.2°/s/%`，即 speed=10 时约 2°/s、speed=30 时约 6°/s；`manual_jog_period_s` 控制步进周期，`manual_jog_max_step_deg` 限制单步角度。

```powershell
python examples/mqtt_frontend_demo.py --task set_manual
python examples/mqtt_frontend_demo.py --task manual_jog --directions increase hold hold hold hold hold --speed 10
python examples/mqtt_frontend_demo.py --task manual_jog --directions hold hold hold hold hold hold
```

响应发布到 `up/manual/joint/jog/response`，错误码包括 `mode_mismatch`、`emergency_stop`、`robot_fault`、`invalid_direction_count`、`invalid_direction`、`invalid_speed`、`robot_not_connected`、`motion_failed`。

### 6.2 采样罐动作（sample_can）

`action` 取值和脉宽由 20261203 协议规定：`none` 0 ms、`motor1_extend` 1000 ms、`motor2_extend` 1500 ms、`unlock` 2000 ms、`motor1_retract` 2500 ms、`motor2_retract` 3000 ms。动作完成后才发布 `up/sample_can/response`。

```powershell
python examples/mqtt_frontend_demo.py --task sample_can --action motor1_extend
```

采样罐执行机构的 CAN 帧格式尚未随协议提供，需在 `config/config.py` 的 `SAMPLE_CAN_CONFIG` 中填入 `can_id`、`high_data`、`low_data` 并设 `enabled=true`；未配置时模块返回 `device_not_connected`，不会猜测报文。

### 6.3 夹爪与灯光控制（UDP 上报）

按 [机械臂手动接口需求V2](机械臂手动接口需求V2.xlsx)「导航控制」页的字节语义，夹爪和灯光由同一帧 `0x2A4` 控制报文下发。现场电脑无法使用 CAN，因此按《UDP2CAN 协议》把该帧封装成 13 字节定长 UDP 报文发给网关（默认 `192.168.1.141:4001`），由网关转成 CAN 帧：`08 00 00 02 A4 <DATA0..DATA7>`，`DATA0` 为夹爪指令（0 无效 / 1 张开 / 2 闭合 / 3 停止），`DATA1` 为灯光指令（0 关闭 / 1 打开）。

报文示例（夹爪闭合、灯光打开）：

```text
08 00 00 02 A4 02 01 00 00 00 00 00 00
```

开合行程时间在 `GRIPPER_CONFIG` 中配置，到时自动补发停止；`CONTROL_UDP_CONFIG` 中设置网关 `host`/`port` 与 `control_id`/`feedback_id`（可留 `local_port` 接收 `0x3B7` 反馈），连接后立即发送、指令变化立即补发、默认 20 ms 周期重发、断开补发停止。现场自检用 `python scripts/_test_control_udp.py`（张开/闭合/灯光），完整协议与网关要求见交付文档 7.6。

## 7. 验证

```powershell
python -B -m unittest discover -s tests -v
```

覆盖普通二维码的四种旋转、真实几何投影、深度不一致拒绝、末端手眼变换、双罐型参数、标定失效处理、模拟抓取、二次定位偏差、夹爪失败、取消、超时、MQTT 重复任务及停止响应。实机验收还需在多次摆放与不同罐型上测量孔位对准和提起成功率。
