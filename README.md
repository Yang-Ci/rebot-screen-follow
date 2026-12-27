<h1 align="center">reBot · 六轴屏幕跟随</h1>

<p align="center">B601-RS　·　RealSense D435i　·　人脸转向与键盘调距</p>

<p align="center">
  <a href="docs/replay.webp"><strong>▶ 观看项目演示</strong></a>
  &nbsp; · &nbsp;
  <a href="#分段回放">分段回放</a>
  &nbsp; · &nbsp;
  <a href="#控制架构与模块索引">控制架构</a>
  &nbsp; · &nbsp;
  <a href="docs/screen-setup.md">安装与调试</a>
  &nbsp; · &nbsp;
  <a href="docs/platforms.md">四平台部署</a>
</p>

<p align="center">
  <a href="docs/replay.webp">
    <img src="docs/replay.webp" width="900" alt="六轴机械臂随目标左右转向，沿 HOME 方向前后移动、独立升降，再切换竖屏并恢复横屏。右侧显示触发圈、调距和旋转进度">
  </a>
</p>

<p align="center"><b>00:46</b> 运动学仿真　·　<b>8</b> 段动作　·　<b>8°</b> 启动　·　<b>2°</b> 停止　·　<b>90°</b> 横竖屏切换</p>

屏幕装在 J6 法兰上，D435i 居中固定在屏幕上方。你坐在屏幕前轻微晃动时，机械臂保持姿态。向旁边移动并停留，屏幕才转向你。按住 **W / S** 调节距离，按住 **↑ / ↓** 调节高度，按 **1** 切换横竖屏，按 **空格** 开始或暂停跟随。

## 分段回放

动图以 4 倍速展示全程。轨迹由项目的六轴控制器和 Pinocchio 模型生成，使用合成目标和理想关节反馈。它展示运动学行为，无法验证真机抖动、负载、碰撞或电机温度。

在仓库根目录运行 `python web/server.py` 后，可以[从头播放](http://127.0.0.1:8765/replay.html?play=1)或点击下表跳转。播放器默认原速，支持拖动进度、切换倍速和旋转视角。整个回放无需摄像头和机械臂。

| 目标与转向 | 距离与姿态 |
| :--- | :--- |
| [**01　轻微晃动**](http://127.0.0.1:8765/replay.html?stage=1&play=1)<br><sub>00:00　目标在启动圈内，六轴保持</sub> | [**05　向后移动**](http://127.0.0.1:8765/replay.html?stage=5&play=1)<br><sub>00:13　S 沿原方向退回</sub> |
| [**02　向左转向**](http://127.0.0.1:8765/replay.html?stage=2&play=1)<br><sub>00:02　偏角持续达标 0.25 秒后启动</sub> | [**06　独立升降**](http://127.0.0.1:8765/replay.html?stage=6&play=1)<br><sub>00:16　上升约 5.7 cm 再下降，保持屏幕朝向</sub> |
| [**03　换向跟随**](http://127.0.0.1:8765/replay.html?stage=3&play=1)<br><sub>00:06　目标跨到另一侧，屏幕换向并停稳</sub> | [**07　切到竖屏**](http://127.0.0.1:8765/replay.html?stage=7&play=1)<br><sub>00:20　仅 J6 转动 90°，J1–J5 保持</sub> |
| [**04　向前移动**](http://127.0.0.1:8765/replay.html?stage=4&play=1)<br><sub>00:11　W 沿 HOME 正前方移动约 7.1 cm</sub> | [**08　恢复横屏**](http://127.0.0.1:8765/replay.html?stage=8&play=1)<br><sub>00:33　J6 返回旋转前的指令角</sub> |

查看自己的轨迹时，在[动作回放](http://127.0.0.1:8765/replay.html)点「打开本机日志」。选择 `logs/servo_*.csv` 查看六轴跟随，选择带回零诊断的 `logs/web_controller_*.log` 查看 J2、J3、J4 的回零末段。曲线只在浏览器本地生成。[如何读曲线](docs/screen-setup.md#回放一次跟随或回零)

## 控制架构与模块索引

```mermaid
flowchart TD
  UI["人脸跟随页 · 主控制台"] --> Host["本机进程管理 · 会话与设备互斥"]
  Host -->|跟随| Run["启停 · 按键有效期"]
  Host -->|示教| Teach["重力示教 · 保存 HOME"]
  Camera["顶置 D435i · 彩色与对齐深度"] --> Vision["画面转正 · 人脸检测 · 深度筛选"]
  Vision --> Select["深度与框关联 · 最近或点选"]
  Select --> Aim["光轴或屏幕中心"]
  Aim --> Servo["屏幕伺服 · 100 Hz"]
  Run --> Servo
  Teach -->|下次初始化| Home["HOME 位姿与前进方向"]
  Home --> Servo
  Home -.-> Preview["离线预估 · 四向行程与首个限制"]
  Preview -.-> UI
  Servo -->|人脸转向与前后调距| IK["速度 IK · 自适应阻尼"]
  Servo -->|独立升降| Lift["约束水平漂移"]
  Lift --> IK
  Servo -->|按键 1| Roll["J6 旋转或返回"]
  IK --> Guard["方向限速 · 关节与工作空间 · 末端净空"]
  Roll --> Guard
  Guard --> Arm["六轴控制器 · J1–J6"]
  Teach --> Arm
  Arm -->|实际角度与驱动状态| FB["反馈采样 · 新鲜度检查"]
  FB --> Servo
  FB -->|实测姿态| Vision
  Servo -.->|遥测与预览| UI
  Servo -.->|日志| Logs["本地曲线回放"]
  Roll -.->|实测到位事件| Desktop["可选桌面方向工具"]
  Arm -->|正常退出或高温| Return["同步回零 · 稳定性确认 · 失能"]
```

图中频率为默认目标值。网页负责发出请求、显示画面与状态。控制进程独占机械臂，伺服按自己的时钟运行。模拟器及浏览器预览的识别结果不会作为真机指令。

| 路径 | 核心逻辑 |
| --- | --- |
| [相机与重连](robot_follow/hardware/camera.py) · [RealSense](realsense_camera.py) | 按型号和序列号绑定 D435i，选择 RGB/BGR 数据流并对齐深度。重连后核对序列号、内参和画面尺寸 |
| [人脸选择](robot_follow/perception/face_selection.py) · [坐标还原](robot_follow/perception/face_geometry.py) | 根据实测姿态转正画面，再将人脸中心映回原始深度像素。在 0.15–2.00 m 有效深度内优先最近的人。当前目标仍在时，其他人比它近超过 6 cm 且持续至少 90 ms 才会切换。点选后只跟踪该临时编号 |
| [屏幕伺服](robot_follow/control/screen_servo.py) · [跟随状态](robot_follow/control/screen_follow.py) | 网页默认 8°，至少 3 个有效新帧、持续 0.25 秒后启动，进入 2° 内减速。命令行和模拟器默认 12°。明确漏检最多保留 150 ms。低帧率时确认记录最多保留 240 ms，过期画面不能继续驱动转向 |
| [末端几何](robot_follow/control/screen_geometry.py) · [行程预估](robot_follow/control/screen_travel.py) | 屏幕、相机和支架用三个包围盒估算最低点。前往 HOME 前采样路径，旋转时求整个 J6 圆弧上的最低点。行程估算复用六轴求解器与限位 |
| [速度 IK](robot_follow/control/kinematics.py) · [方向限位](robot_follow/control/screen_limits.py) | 直接求解阻尼最小二乘方程。用指令与实测两者中较小的余量限制运动，检查解算后残余平移。仅转向时，确认 J6 只影响光轴滚转才允许单独减速 |
| [手动平移](robot_follow/control/screen_jog.py) · [旋转与返回](robot_follow/control/screen_roll.py) | W/S 固定 HOME 轴向。升降约束 X/Y 方向的残余速度。J6 独立规划一次旋转并记住起始角。持续转向超过 6 秒触发暂停，需要检查方向和限位 |
| [按住调距](robot_follow/control/screen_distance.py) · [方向联动](tools/screen_orientation.py) | 调距要求锁定目标、连续有效深度和持续按住。桌面方向工具独立运行，默认只打印到位事件 |
| [网页进程](web/robot_process.py) · [反馈采样](robot_follow/runtime/diagnostics.py) | 旧会话和过期按键不能重启运动。最旧关节回包超过 40 ms 时保持，距上次有效回包满 100 ms 仍缺失则暂停。驱动故障不等待宽限期，恢复后需手动开始 |

诊断时用 `frame_id` 区分相机帧和重复的伺服采样。对照 `camera_roll_deg`、`fb_age_ms`、`motion_mode` 和 `prev_skipped_ticks`，可区分竖屏识别、关节反馈过期、触发限位及控制周期超时。

## 本地运行

网页、3D 模型、相机转接件、检测权重和控制器源码都在本仓库内，详见[资源清单](assets/README.md)。无需另外克隆数字孪生仓库或下载模型。新副本缺少本机零点配置时，控制台只显示装配示意，关节读数留空。真机使用前请按下方说明安装对应平台的依赖、配置本机零点和起点。

从仓库根目录启动本机服务。拖动蓝点和自动演示只需 Python 3.10 或更高版本，不需要相机或机械臂。

```bash
python tools/doctor.py --assets-only
python web/server.py
```

如果系统使用 `python3` 或 Windows 的 `py` 命令，请相应替换 `python`。打开[模拟实验](http://127.0.0.1:8765/screen.html)，把蓝点拖出虚线圈并保持约 0.25 秒，观察屏幕转向。把蓝点移回内圈，观察减速。也可以点击「开启电脑摄像头」，用仓库内置模型测试人脸检测。模拟实验按估算视场角跟随单张人脸，不驱动电机。

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/screen-lab-dark.png">
  <img src="docs/screen-lab-light.png" alt="模拟实验页，左侧显示六轴机械臂和顶置相机，右侧可拖动蓝点并调整启动偏角">
</picture>

## 选择部署平台

| 平台 | D435i 和人脸检测 | 真机控制 |
| --- | --- | --- |
| [Linux x86-64](docs/platforms.md#linux) | RealSense Python 绑定、udev 规则、YuNet | Pinocchio、MotorBridge、SocketCAN |
| [Windows x64](docs/platforms.md#windows) | 64 位 Python、RealSense SDK、YuNet | conda-forge 安装 Pinocchio，本机指令通道，匹配的 CAN 驱动 |
| [NVIDIA Jetson](docs/platforms.md#jetson) | 按 JetPack 选 Python 和 RealSense 包，YuNet 使用 CPU | Linux ARM64 依赖，核对板载或外接 CAN |
| [macOS](docs/platforms.md#macos) | 先用 RealSense Viewer 验机，再检查 Python 绑定和 USB 权限 | 优先 Apple Silicon，需核对 MotorBridge 与适配器支持 |

本次在 Linux x86-64 做了干净环境安装和离线回归。Windows、macOS 与 Jetson 已适配代码和安装路径，仍待对应主机验证相机、驱动和实时控制。CI 覆盖桌面平台的模拟设备测试，无法代替真机验收。

### Linux 快速开始

以下命令以**新环境**为例。已有可用控制环境时先执行自检，避免覆盖依赖或切换已调好的检测器。Windows、Jetson 和 macOS 请按[各平台步骤](docs/platforms.md)安装。

```bash
python3.10 -m venv .venv-arm
source .venv-arm/bin/activate
python -m pip install -r requirements.txt
python tools/install_models.py
python tools/doctor.py
python tools/doctor.py --frames 30
python web/server.py
```

自检默认只检查环境。`--frames 30` 打开相机验证彩色和对齐深度，完成后释放设备。上述命令不会连接 CAN。只做视觉测试可改装 `requirements-screen.txt`，运行 `python palm_follow_grasp.py --screen-follow --no-arm`。有多台 D435i 时，诊断用 `--serial`，视觉命令用 `--camera-serial`，网页从列表选择。

## 从示教到屏幕跟随

**真机初始化会使能 J1–J6 并移动到选定 HOME。** 先核对装配、负载、零点、行程、回零路径和急停。屏幕模式移除了 J7。旧手掌模式即使传入 `--no-gripper` 仍需要 J7。

1. **核对本机配置。** 按下表检查后运行 `python tools/doctor.py --arm`。它会加载六轴模型与原生库，不会发送 CAN 指令。通过自检只说明文件和依赖可用。
2. **保存跟随起点。** 在[主控制台](http://127.0.0.1:8765/)选择「人脸 · 六轴屏幕」。重力示教会使能电机并降低刚度，需要有人扶持。保存后自动回零。已有核实过的 HOME 可以直接选用。
3. **预览并初始化。** 打开[D435i 人脸跟随页](http://127.0.0.1:8765/screen-live.html)，选择相机与 HOME，查看「起点行程」后设置 W/S 速度。默认按镜头光轴转向，实测安装尺寸后可选「按屏幕中心对准人脸」。先预览，确认图像后按页面提示初始化。到位后点击画面获得键盘焦点，再开始跟随。蓝框标出跟随目标，灰框标出其他人脸，橙框表示目标深度无效。
4. **结束测试。** 选择「退出并回零」，等待网页报告回零和失能结果。**关闭浏览器标签页不会停止真机。** 软件暂停不能代替硬件急停。

| 操作 | 跟随开启后的行为 |
| --- | --- |
| 空格 | 页面聚焦时开始或暂停跟随。不会初始化、示教或回零 |
| 点选人脸框 | 在 D435i 跟随页锁定本次目标。点「恢复自动」重新按距离选人。锁定依赖短时位置和深度，不能识别身份 |
| 按住调距 | 锁定目标后可选 50–90 cm，单次最多约 10 cm、6 秒，速度不超过 2 cm/s。松开、深度丢失或到达目标附近立即结束调距 |
| 按住 W / S | 沿本次 HOME 的屏幕正前方或反方向移动，初始化前可设 1–10 cm/s，默认 8 cm/s。可与转向同时进行，无人脸时也可调距 |
| 按住 ↑ / ↓ | 沿基座 Z 轴独立升降，最高 4 cm/s。保持屏幕朝向，松开后重新确认人脸偏移 |
| 松开移动键或网页按钮 | 停止平移。失焦、同时按下两键或超过 200 ms 未续发指令也会停止手动运动 |
| 按 1 | 只转 J6，优先 +90°，其次 −90°。指令角和实测角都要满足完整行程，否则原地提示 |
| 旋转中再按 1 | 中止旋转。旋转时冻结其他轴，不执行人脸转向和 W/S |
| 完成或中止后再按 1 | 返回本次旋转前的 J6 指令角。退出控制进程后清除记忆 |

桌面内容默认由操作系统管理。需要在实测到位后联动桌面时，见[方向工具](docs/screen-setup.md#可选的桌面方向联动)。网页中的「运行监测」可展开六轴温度、扭矩、速度和指令偏差。

### 为什么前进时会提示 Y 下限

**Y 表示底座的左右方向，Z 表示高度。** W/S 沿选定 HOME 的屏幕法线移动。如果起点向侧面偏转，前进也会改变 Y。两张真机页面都会显示实测 Y、指令 Y、下限和剩余距离，以及沿 HOME 前进 10 cm 对应的 Y 变化。

初始化之前切换已保存的 HOME，即可比较四个方向分别能走多远和首先遇到的限制。预估假定关节理想跟随，未覆盖人脸转向、线缆和环境障碍。示例使用模拟反馈。

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/screen-start-dark.png">
  <img src="docs/screen-start-light.png" alt="屏幕跟随页，展开比较所有起点，查看四向行程、首个限制和前进时的 Y 变化">
</picture>

例如下限为 −100 mm，实测 −96 mm，指令 −97 mm，控制器按较小余量 3 mm 制动。靠近边界会提前减速，所以可能还没到 −100 mm 就停住。余量只描述侧向距离。若要增加前后行程，优先选择屏幕朝向更接近基座 X 轴的起点。实测工作区在 [follow.yaml](config/follow.yaml) 的 `workspace.min` 和 `workspace.max` 定义，顺序为 X、Y、Z，单位为米。调整前核对整套装配的扫掠范围，设置在下次初始化生效。

网页按钮和快捷键共用同一套控制逻辑。速度设置是请求上限，关节限速、当前姿态、工作空间和桌面保护可能进一步降速。

### 标定与安全边界

| 文件 | 用途 |
| --- | --- |
| [joint_offset.example.json](config/joint_offset.example.json) | 本机另存为 `config/joint_offset.json`，填入实测数据。模型偏移和 J1–J5 行程修正用弧度，J6 行程用度。两处 `zero_changed_at` 对应同一次写零 |
| `config/home_profiles/` | HOME 是相对于当前电机零点的六轴起点。网页以度显示，文件以弧度存储。退出回零的目标始终是六轴 0° |
| [screen_payload.json](config/screen_payload.json) | 当前模型按整套末端 550 g、安装角 180° 计算。重心是估计值，更换屏幕或支架后需重新核实 |
| [screen_geometry.json](config/screen_geometry.json) | 屏幕、顶置相机、光心、桌面和预留净空。默认是示意尺寸。实测后另存为 `config/screen_geometry.local.json`，详见[测量与坐标](docs/screen-setup.md#测量安装尺寸) |
| [follow.yaml](config/follow.yaml) | 工作空间、速度和观测超时。原有 TCP 限制和新增末端检查同时生效。软件没有覆盖线缆、操作人员、其他连杆及环境障碍 |

J6 按**当前零点**的实测行程与模型范围取交集，再给两端各留 10°。例如已确认 ±100° 时，软限位是 ±90°。本机标定、HOME、日志和相机记录不随仓库发布。重新写零或改变安装后需要重新核对实测范围及 HOME。

普通退出和高温回零共用同步五次轨迹。常规到位条件包括六轴均在 ±1° 内并稳定 0.30 秒。若超时仍不满足条件，控制器会继续支撑并自动复查，残差放宽与紧急保护的条件见[详细策略](docs/return-to-zero.md)。项目当前配置为 MOS 温度 **115°C 预警、125°C 回零、140°C 紧急失能**，使用前按实际驱动规格核实。失能后电机不再提供托力。

## 工程与开发

### 离线回归

在独立测试环境安装 [测试依赖](requirements-test.txt) 和 Node.js 20+。所有测试使用模拟设备。完整套件包含 Linux 信号和管道测试，在 Linux 上运行。

```bash
python -m pip install -r requirements-test.txt
python tools/run_regression.py --portable
python tools/run_regression.py --extended
```

安装 Python Playwright 与 Chromium 后，运行 `python tools/check_screen_ui.py --snapshots`。测试使用模拟反馈、合成图像和项目内的浏览器检测模型，同时验证离线播放器、浅色与暗夜模式、窄屏布局和断流处理。

该命令还会把「模拟实验」和「屏幕跟随」的浅色、暗夜两套截图保存到 `output/validation/readme/`。更新界面后，检查四张 PNG 并复制到 `docs/`，即可同步本页配图。

### 重新生成演示

[轨迹生成器](tools/build_screen_replay.py)使用公开模拟器的初始姿态，在 100 Hz 下调用屏幕控制器，每秒保存 20 组关节角、目标偏角和位移。脚本不读取本机 HOME 或零点。运行网页服务时，[播放器](web/replay.html)直接读取随仓库提供的[轨迹](web/screen-replay.json)。

```bash
python tools/build_screen_replay.py
python tools/pack_replay.py
```

第一条需要 Pinocchio、NumPy 和 PyYAML。第二条仅用 Python 标准库，将模型、轨迹和播放器打包到 `output/screen-follow.html`，可离线双击打开。若需重新录制顶部动图，请先安装 FFmpeg、Playwright 和 Chromium，再执行 `python tools/render_screen_replay.py`。

## 项目来源

本项目从 [reBot_RS_Camera-Follow](https://github.com/Yang-Ci/reBot_RS_Camera-Follow) 的六轴屏幕跟随开发分支独立整理。保留了[腕部相机与夹爪参考](WRIST_FOLLOW.md)和[控制台说明](web/README.md)。

感谢 [TonyWeyyy](https://github.com/TonyWeyyy/Rebot_B601_RS_CV_Control) 提供的视觉控制思路。机械臂控制基于 [LAN-GER/rebot_control](https://github.com/LAN-GER/rebot_control)，三维模型来自 [ReBot Arm Digital Twin RS](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS)。第三方资源的来源及许可说明见[集成资源](assets/README.md)和[相机支架](models/wrist_camera/README.md)。
