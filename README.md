# reBot ScreenFollow

让 B601-RS 机械臂上的显示器朝向人脸。屏幕上方的 RealSense D435i 负责定位，J1–J6 通过逆运动学调整朝向。小幅晃动时屏幕保持稳定，按住 **W / S** 可以单独调整前后距离。

![六轴屏幕跟随模拟实验台，左侧是屏幕和相机的三维装配，右侧是可拖动的人脸目标](docs/screen-demo.png)

## 先试模拟器

用 Python 3.10 或更高版本启动本地网页。拖动目标和演示移动都无需相机、机械臂或 CAN。

```bash
git clone https://github.com/Yang-Ci/rebot-screen-follow.git
cd rebot-screen-follow
python3 web/server.py
```

打开[屏幕跟随实验台](http://127.0.0.1:8765/screen.html)，将蓝点拖到虚线圈外。保持约 0.25 秒后，模型开始转向。进入内圈后模型减速停稳。使用电脑摄像头时，还需要在下方的 `.venv-arm` 环境安装 MediaPipe。

## D435i 与六轴真机

屏幕安装在 J6 法兰上，D435i 居中正立在屏幕上方。屏幕模式不连接 J7。原项目的手掌和夹爪模式仍会使用 J7，包括单独传入 `--no-gripper` 的情况。

### 环境

在 Linux 上配置 Python 3.10、相机 USB 权限和机械臂的 CAN 接口。网页从项目内的 `.venv-arm` 调用控制器。

```bash
python3.10 -m venv .venv-arm
.venv-arm/bin/python -m pip install -r requirements.txt
.venv-arm/bin/python palm_follow_grasp.py --screen-follow --camera d435i --no-arm
```

最后一行只测试视觉。退出视觉预览后再通过网页打开相机。

### 安装与标定

| 项目 | 说明 |
| --- | --- |
| [VESA75 转接板和 D435i 支架](models/wrist_camera/vesa75-d435i/README.md) | 5 mm 板厚，包含 STEP、STL、尺寸图和生成脚本 |
| [屏幕负载](config/screen_payload.json) | 示例总负载为 600 g，重心为估计值。按实际装配核实总质量、重心和安装角 |
| [零点文件格式](config/joint_offset.example.json) | 将本机标定结果放在 `config/joint_offset.json`。模型修正和 J1–J5 限位偏移使用弧度，J6 实测行程使用度。两处 `zero_changed_at` 必须对应同一次写零 |
| [工作空间](config/follow.yaml) | J6 两端各留 10° 余量。例如实际确认可转 ±90° 时，软限位为 ±80°。桌面保护不覆盖显示器边角或线缆 |

公开仓库不含可直接用于真机的电机标定和 HOME。模板中的 `null` 表示待实测的数据。更换设备、重新写零或调整安装后，请重新核对标定、可用行程和起点。

### 启动与操作

1. 打开[控制台](http://127.0.0.1:8765/)，选择「人脸 · 六轴屏幕」。在「重力示教」中设置本机起点。示教需要扶持机械臂，保存后会自动回零。起点保存在 `config/home_profiles/`。
2. 打开[D435i 蓝球跟随页](http://127.0.0.1:8765/screen-live.html)，选择相机和已验证的 HOME。确认运动路径、屏幕和线缆周围的空间以及硬件急停。**初始化真机会使能电机并移动到 HOME。**
3. 到位后点「开始跟随」，再点击相机画面激活键盘。蓝球表示有有效深度的目标，白点表示相机光轴。
4. 按住 **W** 沿所选 HOME 的屏幕正前方移动，按住 **S** 反向移动，松键停止平移。速度上限为 4 cm/s。转向不改变前进方向，平移无需识别到人脸。
5. 「暂停跟随」停止转向和平移。「退出并回零」会让机械臂回到电机零位并失能。关闭浏览器页面不会停止真机。

### 跟随与回零

- 在 0.15–2.00 m 深度范围内优先选择最近的人脸。距离相差不超过 6 cm 时优先保持原目标。
- 蓝球页默认偏角达到 8° 并持续 0.25 秒后转向，回到 2° 内减速停止。模拟器和命令行默认启动角为 12°。短暂漏检可保留 150 ms 的跟随状态。
- 到达 HOME 后逐轴核对电机回传和直接读数，允许偏差 0.5°。以 100 Hz 读取缓存，最旧一轴超过 40 ms 即保持。距上次有效回传满 100 ms 仍缺失时暂停，恢复后需手动开始跟随。

#### 六轴屏幕回零

普通退出和高温回零共用[关节轨迹规划器](vendor/rebot_control/rebot/return_motion.py)。回零目标是六个电机各自的 0°，示教保存的 HOME 用于初始化并确定 W/S 的平移方向。

1. 读取关节角，首帧沿用之前的支撑指令。在实测姿态上用至少 0.5 秒把位置保持产生的支撑逐步交给重力前馈。高温打断示教时，从实际发出的力矩和刚度开始过渡。
2. 交接完成后，六轴同步向零位移动。交接和移动均按 200 Hz 规划五次曲线，两端速度和加速度为零。移动至少 3 秒，按最大关节行程和峰值限速计算时长。当前两种回零均限速 30°/s，高温时取普通与高温限速的较小值。
3. 零位保持 0.3 秒后失能。日志记录支撑交接、移动时长、指令与反馈，以及最长发包间隔。

回零全程保留 MIT 位置控制。位置项让各轴跟住轨迹，阻尼项抑制运动，重力前馈分担屏幕和臂体重量。J4 的 Kd 保持 5，见 [RS00 手册第 19 页](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=19)。

最后 0.5 秒内，若 J4 指令距离零位不超过 0.15°，且实测角在零位正侧 1° 内向外回弹，[末段控制](robot_follow/control/return_damping.py)根据回弹量和速度小幅减小正向重力前馈。保留 0.03° 死区，减力上限取 0.08 N·m 和当前前馈的 5% 中较小者。日志记录最大减力和末帧减力，便于对照 J4 反馈。这个调整只作用于六轴屏幕跟随退出和高温回零。

无法取得有效起点或支撑交接校验失败时，控制器回退到位置回零。回零中重力计算失败或反馈过期时，已施加的补偿在 0.5 秒内渐退。实机下沉量和抖动仍需现场验证。

### 电机高温保护

控制器每秒读取两次各关节的 MOS 温度。蓝球页和主控制台会显示触发关节及触发时的温度。温度保护在控制器内执行，关闭网页后仍然生效。

| 任一电机的 MOS 温度 | 控制器动作 |
| --- | --- |
| 达到 115°C | 预警并继续运行。该关节降到 113°C 以下时解除预警 |
| 达到 125°C | 停止当前运动，执行高温回零，随后失能。目标是电机零位 |
| 达到 140°C | 优先紧急失能。高温回零途中达到该阈值也会中止回零 |

高温回零在交接、移动和末端保持期间继续检查温度，优先读取 40 ms 内的电机回传，缓存不完整或过期时主动查询。请为自动回零保留空间。上述数值是[项目控制器配置](vendor/rebot_control/config/rebotarm_rs.yaml)，使用前请按实际电机和驱动规格核实。未读到有效温度时，软件无法据此触发保护。

## 离线测试

使用独立的测试环境和 Node.js 20 或更高版本。测试使用模拟设备。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-test.txt
.venv/bin/python tools/run_regression.py --extended
```

## 项目来源

本项目从 [reBot_RS_Camera-Follow](https://github.com/Yang-Ci/reBot_RS_Camera-Follow) 的六轴屏幕跟随开发分支独立整理。保留了[腕部相机与夹爪参考](WRIST_FOLLOW.md)和[控制台说明](web/README.md)。

感谢 [TonyWeyyy](https://github.com/TonyWeyyy/Rebot_B601_RS_CV_Control) 提供的视觉控制思路。机械臂控制基于 [LAN-GER/rebot_control](https://github.com/LAN-GER/rebot_control)，三维模型来自 [ReBot Arm Digital Twin RS](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS)。第三方资源的来源及许可说明见[集成资源](assets/README.md)和[相机支架](models/wrist_camera/README.md)。
