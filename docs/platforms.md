# D435i 屏幕跟随的跨平台安装

从项目根目录执行命令。先选 [Linux](#linux)、[Windows](#windows)、[Jetson](#jetson) 或 [macOS](#macos) 建立环境，再做[模型安装与自检](#模型安装与自检)。这些步骤不会使能电机。

| 想验证的功能 | 需要安装的内容 |
| --- | --- |
| 电脑自带摄像头和网页模拟 | Python 3.10–3.12，运行 `python web/server.py`，打开[实验台](http://127.0.0.1:8765/screen.html) |
| D435i 取流、人脸检测和距离显示 | [视觉依赖](../requirements-screen.txt)、相机的 Python 绑定和本地模型 |
| J1–J6 运动学、重力示教和真机跟随 | [完整依赖](../requirements.txt) 包括视觉依赖和[机械臂依赖](../requirements-arm.txt)。另需相机与 CAN 驱动、本机标定和已核实的负载参数 |

新环境可直接使用内置 OpenCV YuNet。已有可用环境先运行 `python tools/doctor.py` 确认当前检测器。安装本地 YuNet 模型会改变自动选择的后端。旧腕部手掌模式请用[独立环境](../WRIST_FOLLOW.md)，避免新旧依赖互相覆盖。

刚下载或复制仓库后，先用 `python tools/doctor.py --assets-only` 检查本地检测模型、浏览器运行时、URDF 引用和网格，无需安装 Python 第三方包。屏幕安装尺寸、行程预估和各平台桌面方向工具见[屏幕调试指南](screen-setup.md)。

## Linux

以下以 Ubuntu 22.04 x86-64 为例。Ubuntu 24.04 可把 `python3.10` 换成 `python3.12`。先按 [RealSense 的 Ubuntu 安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md) 配置软件源，再装 USB 访问规则。安装规则后重新插拔相机。

```bash
sudo apt-get update
sudo apt-get install python3-venv libgl1 libglib2.0-0 librealsense2-udev-rules
python3.10 -m venv .venv-arm
source .venv-arm/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

只验证视觉时，最后一行改用 `requirements-screen.txt`。需要桌面工具时可另装 `librealsense2-utils`。在同一终端继续[自检](#模型安装与自检)。

使用 Linux SocketCAN 时，先用 `ip -details link show can0` 查看实际接口和比特率。若接口是 `can1`，在启动网页前设置 `export REBOT_CAN_CHANNEL=can1`。Linux 通道名不加 `@比特率`，接口配置遵循[适配器和 MotorBridge 的约定](https://pypi.org/project/motorbridge/0.6.0/)。

## Windows

使用 64 位 Windows 和 PowerShell。只看 D435i 时，可以使用系统的 Python 3.11 和虚拟环境，无需 Conda。

```powershell
py -3.11 -m venv .venv-arm
.\.venv-arm\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements-screen.txt
```

如果终端禁止激活脚本，后续命令中的 `python` 直接换成 `.\.venv-arm\Scripts\python.exe`。安装 [RealSense SDK 桌面工具](https://github.com/realsenseai/librealsense/releases) 可辅助核对设备。还需在系统相机隐私设置中允许桌面应用访问相机。

**需要六轴控制时**，改用下列独立的 Conda 环境。Windows 的依赖清单跳过了 pip 包 `pin`，通过 [conda-forge 的 win-64 包](https://anaconda.org/conda-forge/pinocchio) 安装 Pinocchio。在支持 `conda activate` 的 PowerShell 中执行。

```powershell
conda create --name rebot-screen --channel conda-forge --override-channels python=3.11 pip "pinocchio>=3.9,<4" "numpy>=2,<2.4"
conda activate rebot-screen
python -m pip install -r requirements.txt
$env:REBOT_PYTHON = (python -c "import sys; print(sys.executable)")
python -c "import pinocchio; print(pinocchio.__version__)"
```

每次重新打开终端都要激活这个环境并设置 `REBOT_PYTHON`，让网页子进程继承同一解释器和 DLL 搜索路径。PCAN-USB 需匹配的 PEAK 驱动和 [PCAN-Basic](https://www.peak-system.com/products/software/development-packages/pcan-basic/?L=1)。[MotorBridge 0.6 的 Windows 支持为实验性](https://pypi.org/project/motorbridge/0.6.0/)。仅在已核实使用第一路 PCAN-USB 且总线速率为 1 Mbit/s 时，设置 `$env:REBOT_CAN_CHANNEL = "can0@1000000"`。

## Jetson

先运行 `cat /etc/nv_tegra_release` 和 `python3 --version`。根据 [RealSense 官方 ARM64 安装包说明](https://pypi.org/project/pyrealsense2/)，相机绑定的 Python 版本决定了对应的 JetPack 和 CUDA 版本。选错后，导入可能成功，彩色转换或深度对齐仍会失败。

| 系统 | 本项目使用的解释器 | 相机绑定 |
| --- | --- | --- |
| JetPack 6 | `python3.10` | 对应的 `aarch64` 预编译包 |
| JetPack 7 | `python3.12` | 对应的 `aarch64` 预编译包 |
| JetPack 5 | 单独安装 Python 3.10 和对应开发头文件 | 官方预编译包面向 Python 3.9，低于项目要求，需从源码构建 |

按 [RealSense 的 Jetson 指南](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md) 配置软件源和 USB 权限。JetPack 6 和 7 用下列命令，`python3` 须与上表匹配。

```bash
sudo apt-get install python3-venv libgl1 libglib2.0-0 librealsense2-udev-rules
python3 -m venv .venv-arm
source .venv-arm/bin/activate
python -m pip install --upgrade pip
python -m pip install --only-binary=:all: -r requirements.txt
```

只验证视觉时，最后一行改用 `requirements-screen.txt`。使用已配置的板载或外接 SocketCAN 接口时，按 [Linux](#linux) 设置通道。无桌面的开发板可运行 `python palm_follow_grasp.py --screen-follow --no-arm --headless`，用 Ctrl+C 退出。

**JetPack 5** 先准备 Python 3.10、对应的 `venv` 和开发头文件。在虚拟环境内生成一份跳过预编译相机包的临时依赖清单，再按[源码构建](#源码构建相机绑定)安装。此后重复安装完整清单会引入不匹配的预编译包。

```bash
sudo apt-get install build-essential cmake git pkg-config libusb-1.0-0-dev libssl-dev libudev-dev
python3.10 -m venv .venv-arm
source .venv-arm/bin/activate
python -m pip install --upgrade pip
grep -v '^pyrealsense2' requirements-screen.txt > "$VIRTUAL_ENV/vision-local.txt"
python -m pip install -r "$VIRTUAL_ENV/vision-local.txt"
```

需要六轴环境时另装 `python -m pip install -r requirements-arm.txt`，逐项检查系统运行库。JetPack 5 的构建与兼容性仍需在目标板验证。

## macOS

先用 [Homebrew 的 librealsense](https://formulae.brew.sh/formula/librealsense) 检查 USB 枚举、彩色流与深度流。该包提供 `rs-enumerate-devices` 和 `realsense-viewer`。检查完成后退出 Viewer，释放相机。

```bash
brew install librealsense python@3.11
rs-enumerate-devices
realsense-viewer
```

[RealSense 的 macOS 说明](https://github.com/realsenseai/librealsense/blob/master/doc/installation_osx.md) 提醒，macOS 12 及以上的 libusb 访问可能需要提升权限。检查系统的相机权限、USB 配件访问权限和其他程序占用情况。若只有管理员能枚举或开流，先解决普通用户的访问问题。**不要使用 sudo 启动网页、相机控制进程或机械臂程序。**

桌面工具与 Python 绑定分开安装。优先使用 Apple Silicon 原生终端，确认下面命令报告 `arm64`。

```bash
"$(brew --prefix python@3.11)/bin/python3.11" -m venv .venv-arm
source .venv-arm/bin/activate
python -c "import platform; print(platform.machine())"
python -m pip install --upgrade pip
python -m pip install -r requirements-screen.txt
```

选择一种绑定方式，避免两个版本同时提供 `pyrealsense2`。

- **macOS 15 及以上、Apple Silicon** 可用[社区构建的 2.56.5](https://pypi.org/project/pyrealsense2-macosx/2.56.5/)，执行 `python -m pip install pyrealsense2-macosx==2.56.5`。它与 Linux 和 Windows 使用的官方包版本不同，务必实际读取 30 帧。
- **较早的 macOS 或 Intel Mac**，或希望使用上游源码时，先执行 `brew install cmake libusb pkg-config openssl`，再按下节构建。编译器、Python 和依赖库的架构要一致。

Apple Silicon 上需要六轴控制时再执行 `python -m pip install -r requirements-arm.txt`。使用 PCAN-USB 时检查 [MacCAN 的 PCBUSB 运行库](https://mac-can.github.io/drivers/libPCBUSB.html) 是否与适配器匹配。[MotorBridge 0.6.0 未提供 Intel Mac 官方安装包](https://pypi.org/project/motorbridge/0.6.0/)，Intel Mac 可先验证网页模拟与视觉，不应假定六轴控制可直接运行。

## 源码构建相机绑定

仅用于上述需要自行构建的环境。先激活虚拟环境，并准备 Git、C++ 编译器、CMake、libusb 和对应 Python 开发文件。示例采用 [RealSense SDK v2.59.2 测试版](https://github.com/realsenseai/librealsense/releases/tag/v2.59.2)，使用 RSUSB 并把 SDK 静态链接进 Python 扩展。按[官方 Python 构建说明](https://github.com/realsenseai/librealsense/blob/master/wrappers/python/readme.md)指定解释器，避免编译到系统 Python。

```bash
RS_SRC="$HOME/src/librealsense-2.59.2"
RS_BUILD="$VIRTUAL_ENV/build-realsense"
mkdir -p "$HOME/src"
git clone --depth 1 --branch v2.59.2 https://github.com/realsenseai/librealsense.git "$RS_SRC"
cmake -S "$RS_SRC" -B "$RS_BUILD" \
  -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
  -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
  -DBUILD_SHARED_LIBS=OFF -DBUILD_PYTHON_BINDINGS=ON \
  -DPYTHON_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')"
cmake --build "$RS_BUILD" --target pyrealsense2 --parallel 2
find "$RS_BUILD" -name 'pyrealsense2*.so'
```

用上一步找到的扩展文件**所在目录**设置 `PYTHONPATH`，并在同一个终端运行自检与网页。例如文件位于构建目录的 `wrappers/python` 下时执行下列命令。更换 Python 版本或架构后需重新构建。

```bash
export PYTHONPATH="$VIRTUAL_ENV/build-realsense/wrappers/python${PYTHONPATH:+:$PYTHONPATH}"
python -c "import pyrealsense2 as rs; print(rs.__file__)"
```

## 模型安装与自检

在已激活的环境中执行。网页默认查找项目内的 `.venv-arm/bin/python` 或 `.venv-arm\Scripts\python.exe`。使用其他环境时，Linux、Jetson 和 macOS 可设置 `export REBOT_PYTHON="$(python -c 'import sys; print(sys.executable)')"`，Windows 见上文。

```bash
python -m pip check
python tools/install_models.py
python tools/doctor.py
```

[安装脚本](../tools/install_models.py)从仓库内的 [assets/face-models](../assets/face-models/) 离线校验并复制 YuNet 和浏览器全范围模型到 `config/`。这一步可选。控制端优先读取环境变量 `REBOT_FACE_MODEL`，显式空值选择 MediaPipe。未设置时依次尝试本地 `config/` 中的 YuNet、已有 MediaPipe FaceDetection 和仓库内置 YuNet。已有可用的 MediaPipe 控制环境时，复制 YuNet 到 `config/` 会改变默认检测器。也可用 `python tools/install_models.py --from-dir ./offline-models` 指定同名文件的本地来源。脚本校验长度和 SHA-256，保留已存在的不同文件。

| 文件 | 用途 |
| --- | --- |
| `face_detection_yunet_2023mar.onnx` | 控制端检测。`--only yunet` 单独安装。环境变量 `REBOT_FACE_MODEL` 可指定其他兼容的本地 YuNet 文件 |
| `face_detection_full_range_sparse.tflite` | 浏览器模拟与独立预览直接使用仓库内置文件。`--only browser` 可选，会单独复制到 `config/` |

`tools/doctor.py` 默认只检查环境。连接 D435i、关闭其他预览程序后，再逐步验证取流。

```bash
python tools/doctor.py --camera
python tools/doctor.py --frames 30
python palm_follow_grasp.py --screen-follow --no-arm
```

- `--camera` 只枚举设备。`--frames 30` 会打开相机，检查配对图像的尺寸、格式、深度单位和非零深度占比，随后释放设备。全零深度会报错。
- 多台 D435i 时，将取流命令改为 `python tools/doctor.py --frames 30 --serial 设备序列号`。视觉窗口使用 `python palm_follow_grasp.py --screen-follow --no-arm --camera-serial 设备序列号`。将示例中的序列号替换为枚举结果，保留前导零。
- 在视觉窗口按小写 `q` 退出并释放相机。执行 `python web/server.py` 后打开[人脸跟随页](http://127.0.0.1:8765/screen-live.html)，从列表选择相机并点「仅预览」。
- 六轴环境另运行 `python tools/doctor.py --arm`。它加载 MotorBridge、Pinocchio 和六轴模型，检查本机 `config/joint_offset.json` 及 J6 行程。它不打开 CAN，也无法确认实物通道、线路、负载或运动路径。开始示教或初始化前，请按[真机检查步骤](../README.md#从示教到屏幕跟随)逐项确认。

**验证范围**　Linux x86-64 完成了离线回归和本机依赖检查。Linux x86-64 的 Python 3.10、Windows x64 和 Apple Silicon 的 3.11、Linux ARM64 的 3.10 与 3.12 均检查了 pip 依赖的二进制包解析。其余平台的相机取流、CAN 驱动、实时控制和源码构建仍需在对应主机上验证。
