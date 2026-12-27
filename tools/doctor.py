#!/usr/bin/env python3
"""检查屏幕跟随环境。默认不访问设备，所有模式均不连接 CAN、不保存图像。"""
import argparse
from importlib.util import find_spec
import math
import os
from pathlib import Path
import platform
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))

from robot_follow.hardware import realsense_sdk as sdk
from tools.project_assets import check_assets


def system_name():
    name = platform.system()
    if name == 'Linux':
        try:
            model = Path('/proc/device-tree/model').read_text(errors='replace').strip('\0\n')
        except OSError:
            model = ''
        if 'jetson' in model.lower():
            return f'Linux ({model})'
        if Path('/etc/nv_tegra_release').is_file():
            return 'Linux (NVIDIA Tegra / Jetson)'
    return 'macOS' if name == 'Darwin' else name


def report_environment():
    print(f'[系统] {system_name()} {platform.release()}  {platform.machine()}')
    print(f'[Python] {platform.python_version()}  {sys.executable}')
    print(f'[项目] {ROOT}  工作目录 {Path.cwd()}')
    for name in ('realsense-viewer', 'rs-enumerate-devices'):
        print(f'[可选工具] {name}  {shutil.which(name) or "未在 PATH 中找到"}')
    # Resolve paths only. Importing the motor SDK is unnecessary for vision.
    for name in ('pinocchio', 'motorbridge', 'scipy'):
        try:
            spec = find_spec(name)
        except (ImportError, ValueError):
            spec = None
        print(f'[机械臂可选库] {name}  {spec.origin if spec else "未找到"}')
    if sys.platform == 'darwin':
        print('[macOS] 请核对解释器和 librealsense Python 绑定的架构及 PYTHONPATH。'
              'Viewer 能打开相机仅代表桌面工具可用。' + sdk.connection_hint())


def check_detector():
    import cv2
    from robot_follow.perception.face_detectors import YuNet, mediapipe_detector_type, selected_face_model

    print(f'[OpenCV] {cv2.__version__}  {cv2.__file__}')
    path = selected_face_model()
    if path:
        YuNet(path).close()
        return f'OpenCV YuNet  {Path(path).expanduser().resolve()}'
    mediapipe_detector_type()
    return 'MediaPipe FaceDetection 可导入'


def check_arm():
    """Import native modules and build the model without creating a CAN controller."""
    from motorbridge import Controller, Mode, abi_version, platform_hints
    from rebot_adapter import URDF_PATH, B601_RS_JOINT_NAMES, model_motor_limits
    from robot_follow.hardware.screen_model import screen_model, screen_camera_rotation
    from robot_follow.configuration.screen_geometry import load_geometry
    from robot_follow.control.screen_geometry import ScreenGeometry
    if not callable(Controller) or Mode is None:
        raise RuntimeError('MotorBridge 接口不完整')
    version = abi_version()
    print(f'[MotorBridge] ABI {version}')
    if sys.platform == 'win32' and not platform_hints.can_load_pcanbasic_windows():
        print('[提示] 未能加载 PCANBasic.dll，使用 PCAN 前请检查 Windows 驱动')
    if sys.platform == 'darwin' and not platform_hints.can_load_pcbusb():
        print('[提示] 未能加载 libPCBUSB.dylib，使用 PCAN 前请检查 macOS 驱动')
    model = screen_model(URDF_PATH)
    geometry = ScreenGeometry(load_geometry(ROOT), screen_camera_rotation())
    label = '实测配置' if geometry.measured else '示意尺寸，使用前请实测'
    print(f'[末端几何] {label}，桌面上方预留 {geometry.margin*1000:.0f} mm')
    low, high = model_motor_limits(model, B601_RS_JOINT_NAMES)
    channel = os.environ.get('REBOT_CAN_CHANNEL', '使用控制器配置').strip()
    if not channel:
        raise ValueError('REBOT_CAN_CHANNEL 不能为空')
    path = ROOT / 'config/joint_offset.json'
    if not path.is_file():
        raise RuntimeError('模型已加载，仍缺少本机 config/joint_offset.json')
    import json
    data = json.loads(path.read_text(encoding='utf-8'))
    if not data.get('j6_travel') or not data.get('zero_changed_at'):
        raise RuntimeError('请核对本机 J6 的实测行程和零点时间')
    return (f'J1–J6 模型可加载，J6 软件范围 {math.degrees(low[5]):.1f}° 至 '
            f'{math.degrees(high[5]):.1f}°，通道 {channel}。未访问 CAN 或验证实物')


def check_sdk():
    rs = sdk.load_realsense()
    return f'pyrealsense2 {getattr(rs, "__version__", "")}  {rs.__file__}'


def check_frames(serial, count):
    import numpy as np
    from realsense_camera import RealSenseCamera

    camera = RealSenseCamera(serial=serial)
    try:
        if not camera.has_color:
            raise RuntimeError('相机仅提供红外画面，无法验证 RGB-D')
        shape = camera.height, camera.width
        nonzero = 0
        for index in range(1, count+1):
            image, depth, scale = camera.get_frames()
            if image is None or depth is None:
                raise RuntimeError(f'第 {index} 帧超时或缺少对齐的彩色图或深度图。{sdk.connection_hint()}')
            if (image.shape != (*shape, 3) or image.dtype != np.uint8
                    or depth.shape != shape or depth.dtype != np.uint16):
                raise RuntimeError(f'第 {index} 帧 RGB-D 尺寸或格式无效')
            if scale is None or not math.isfinite(scale) or scale <= 0:
                raise RuntimeError(f'第 {index} 帧深度单位无效')
            nonzero += np.count_nonzero(depth)
        if not nonzero:
            raise RuntimeError('深度图全部为零，请检查镜头遮挡和目标距离')
        coverage = nonzero / (count * camera.height * camera.width)
        return f'{serial}  {count} 帧 RGB-D  {camera.width}x{camera.height}  非零深度占比 {coverage:.1%}'
    finally:
        camera.stop()


def check_camera(serial, frames):
    devices = sdk.list_d435i()
    if not devices:
        raise RuntimeError(f'未发现 D435i。{sdk.connection_hint()}')
    for device in devices:
        print(f'[设备] {device["name"]}  序列号 {device["serial"]}')
    matches = [d for d in devices if serial is None or d['serial'] == serial]
    if not matches:
        raise RuntimeError(f'未发现指定序列号的 D435i ({serial})')
    if not frames:
        return f'匹配 {len(matches)} 台 D435i，未打开视频流'
    if len(matches) != 1:
        raise RuntimeError('发现多台 D435i，请用 --serial 指定一台')
    return check_frames(matches[0]['serial'], frames)


def probe(name, action, *args):
    try:
        result = action(*args)
    except Exception as exc:
        # Finish independent checks even when a native library cannot load.
        print(f'[失败] {name}  {exc}')
        return False
    print(f'[通过] {name}  {result}')
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets-only', action='store_true', help='仅验证项目内资源，无需安装依赖')
    parser.add_argument('--arm', action='store_true', help='仅加载机械臂原生库和六轴模型，检查本机标定，不打开 CAN')
    parser.add_argument('--camera', action='store_true', help='枚举 D435i，默认不开流')
    parser.add_argument('--frames', type=int, metavar='N', help='枚举并读取 N 帧对齐的 RGB-D')
    parser.add_argument('--serial', metavar='SERIAL', help='选择 D435i 序列号，多台相机开流时必填')
    args = parser.parse_args(argv)
    if args.assets_only:
        if args.arm or args.camera or args.serial is not None or args.frames is not None:
            parser.error('--assets-only 仅检查项目文件，不能和设备选项混用')
        return 0 if probe('仓库资源', check_assets, ROOT) else 1
    if args.frames is not None and args.frames < 1:
        parser.error('--frames 必须是正整数')
    if args.serial is not None and (not args.serial.strip() or not (args.camera or args.frames)):
        parser.error('--serial 需要非空序列号并配合 --camera 或 --frames')
    report_environment()
    detector_ok = probe('人脸检测器', check_detector)
    sdk_ok = probe('RealSense SDK', check_sdk)
    if sdk_ok and (args.camera or args.frames):
        sdk_ok = probe('D435i', check_camera, args.serial, args.frames)
    arm_ok = not args.arm or probe('六轴环境', check_arm)
    return 0 if detector_ok and sdk_ok and arm_ok else 1


if __name__ == '__main__':
    if sys.platform == 'win32' and not sys.stdout.isatty():
        sys.stdout.reconfigure(encoding='utf-8')
    raise SystemExit(main())
