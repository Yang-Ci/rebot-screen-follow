"""Lazy RealSense bindings and serial-based D435i discovery, without opening streams."""
import importlib
import platform
import re
import sys


def connection_hint():
    if sys.platform == 'darwin':
        access = '检查 macOS 的相机权限和 USB 配件访问权限'
    elif sys.platform == 'win32':
        access = '检查 Windows 相机隐私设置和设备管理器'
    else:
        access = '检查 Linux / Jetson 的 USB 权限和 librealsense udev 规则'
    return f'请关闭 RealSense Viewer 和其他占用相机的程序，检查 USB 连接，{access}'


def load_realsense():
    """Accept a wheel or a source tree with the extension in a namespace package."""
    try:
        rs = importlib.import_module('pyrealsense2')
        if not hasattr(rs, 'context'):
            rs = importlib.import_module('pyrealsense2.pyrealsense2')
        if not all(callable(getattr(rs, attr, None)) for attr in ('context', 'pipeline', 'config')):
            raise ImportError('缺少 context、pipeline 或 config，检查是否导入了同名目录')
        return rs
    except (ImportError, OSError, RuntimeError) as exc:
        if sys.platform == 'darwin':
            hint = '检查 macOS 上 librealsense 的 Python 绑定、解释器架构和 PYTHONPATH'
        elif sys.platform == 'win32':
            hint = '检查 Windows 上 pyrealsense2 与 Python 版本、架构及 DLL 依赖'
        else:
            hint = '检查 Linux / Jetson 上的 pyrealsense2 与 librealsense 动态库版本和架构'
        raise RuntimeError(f'加载 pyrealsense2 失败（{platform.machine()}，{sys.executable}）'
                           f'。{hint}。{exc}') from exc


def _devices(rs):
    try:
        return [(device, device.get_info(rs.camera_info.name),
                 device.get_info(rs.camera_info.serial_number))
                for device in rs.context().query_devices()]
    except (RuntimeError, OSError) as exc:
        raise RuntimeError(f'RealSense 设备查询失败。{connection_hint()}。{exc}') from exc


def _is_d435i(name):
    return bool(re.search(r'\bD435i\b', name, re.IGNORECASE))


def list_d435i():
    return [{'model': 'd435i', 'name': name, 'serial': serial}
            for _, name, serial in _devices(load_realsense()) if _is_d435i(name) and serial]


def select_d435i(rs, serial):
    """Bind even a single auto-selected D435i by serial before pipeline.start."""
    matches = []
    for device, name, found in _devices(rs):
        if not found or (serial and found != serial):
            continue
        if _is_d435i(name):
            matches.append((device, name, found))
        elif serial:
            raise ValueError(f'所选设备不是 D435i，实际型号为 {name}')
    if not matches:
        target = f'D435i ({serial})' if serial else 'D435i'
        raise RuntimeError(f'未发现 {target}。{connection_hint()}')
    if len(matches) != 1:
        raise RuntimeError('发现多台 D435i，请在网页选择相机，或用 --camera-serial 指定序列号')
    return matches[0]
