#!/usr/bin/env python3
"""Watch completed J6 turns on one local screen session. Read-only unless --apply."""
from __future__ import annotations

import argparse
import ctypes
import http.client
import json
import math
import re
import subprocess
import sys
import time


BACKENDS = ('windows', 'xrandr', 'wlr-randr', 'displayplacer')


class SessionTurns:
    """Ignore pre-existing, skipped, stale and repeated events. Never follow a new session."""

    def __init__(self):
        self.session = self.last = None

    def observe(self, event):
        session = event.get('session')
        if self.session is not None and session != self.session:
            raise RuntimeError('原控制会话已结束，方向监听已退出')
        if type(session) not in (int, float) or not math.isfinite(session) or session <= 0:
            return None
        seq, turn = event.get('sequence'), event.get('turn')
        if type(seq) is not int or seq < 0 or type(turn) is not int or turn not in (-1, 0, 1):
            return None
        self.session = session
        previous = self.last
        if previous is None or seq > previous:
            self.last = seq
        if previous is not None and seq == previous+1 and event.get('fresh') is True:
            return turn
        return None


def get_status(port):
    # Use loopback, without proxy settings, redirects or a writable API.
    connection = http.client.HTTPConnection('127.0.0.1', port, timeout=.4)
    try:
        connection.request('GET', '/api/screen/orientation')
        response = connection.getresponse()
        if response.status != 200:
            raise RuntimeError('请使用带方向事件接口的本机控制台')
        event = json.loads(response.read(2048))
        if not isinstance(event, dict):
            raise ValueError('本机事件格式无效')
        return event
    finally:
        connection.close()


def validate_output(backend, output):
    if backend not in BACKENDS:
        raise ValueError('未选择支持的显示后端')
    pattern = r'\\\\\.\\DISPLAY[1-9][0-9]*' if backend == 'windows' else r'[a-zA-Z0-9][a-zA-Z0-9._:-]{0,127}'
    if not isinstance(output, str) or not re.fullmatch(pattern, output):
        raise ValueError('需要显式提供单个显示器标识')


def command(backend, output, degree):
    """Use fixed executables and separate arguments. Never invoke a shell."""
    validate_output(backend, output)
    if degree not in (0, 90, 270):
        raise ValueError('只允许横屏和两个竖屏方向')
    if backend == 'xrandr':
        return ['xrandr', '--output', output, '--rotate', {0:'normal', 90:'left', 270:'right'}[degree]]
    if backend == 'wlr-randr':
        return ['wlr-randr', '--output', output, '--transform', str(degree) if degree else 'normal']
    if backend == 'displayplacer':
        return ['displayplacer', f'id:{output} degree:{degree}']
    return None


class DisplayMode(ctypes.Structure):
    """Display branch of the 220-byte Win32 DEVMODEW (fixed-width Windows types)."""
    _fields_ = [
        ('device', ctypes.c_uint16*32), ('spec', ctypes.c_uint16), ('driver', ctypes.c_uint16),
        ('size', ctypes.c_uint16), ('extra', ctypes.c_uint16), ('fields', ctypes.c_uint32),
        ('x', ctypes.c_int32), ('y', ctypes.c_int32), ('orientation', ctypes.c_uint32),
        ('fixed_output', ctypes.c_uint32), ('printer', ctypes.c_uint16*5),
        ('form', ctypes.c_uint16*32), ('dpi', ctypes.c_uint16), ('bits', ctypes.c_uint32),
        ('width', ctypes.c_uint32), ('height', ctypes.c_uint32), ('tail', ctypes.c_uint32*10),
    ]


def set_windows(output, degree, user32=None):
    validate_output('windows', output)
    if degree not in (0, 90, 270):
        raise ValueError('显示器方向无效')
    if user32 is None:
        user32 = ctypes.WinDLL('user32')
    mode = DisplayMode()
    mode.size = ctypes.sizeof(mode)
    device = ctypes.c_wchar_p(output)
    if not user32.EnumDisplaySettingsW(device, -1, ctypes.byref(mode)):  # ENUM_CURRENT_SETTINGS
        raise RuntimeError('无法读取目标显示器的当前模式')
    orientation = degree//90
    if mode.orientation == orientation:
        return
    if (mode.orientation % 2) != orientation % 2:
        mode.width, mode.height = mode.height, mode.width
    mode.orientation = orientation
    mode.fields = 0x80 | 0x80000 | 0x100000  # DM_DISPLAYORIENTATION | DM_PELSWIDTH | DM_PELSHEIGHT
    for flags in (2, 0):  # CDS_TEST, then apply without writing the registry
        result = user32.ChangeDisplaySettingsExW(device, ctypes.byref(mode), None, flags, None)
        if result:
            raise RuntimeError(f'显示驱动拒绝旋转，错误 {result}')


def apply(backend, output, degree):
    args = command(backend, output, degree)
    permitted = {'windows':'win32', 'xrandr':'linux', 'wlr-randr':'linux', 'displayplacer':'darwin'}
    if sys.platform != permitted[backend]:
        raise ValueError('所选显示后端不适用于本机')
    if args is None:
        set_windows(output, degree)
    else:
        subprocess.run(args, check=True, timeout=5, stdin=subprocess.DEVNULL)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--watch', action='store_true', help='监听本次已就绪的屏幕会话')
    parser.add_argument('--backend', choices=BACKENDS)
    parser.add_argument('--output', help='机械臂上显示器的精确标识')
    parser.add_argument('--positive', choices=(90, 270), type=int, help='J6 正向旋转对应的系统角度')
    parser.add_argument('--apply', action='store_true', help='实际改变指定显示器的方向，默认仅打印')
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error('端口无效')
    if args.apply and not (args.watch and args.backend and args.output and args.positive):
        parser.error('应用方向需同时指定 --watch、--backend、--output 和 --positive')
    try:
        if args.apply:
            validate_output(args.backend, args.output)
        turns = SessionTurns()
        while True:
            start = time.monotonic()
            event = get_status(args.port)
            first = turns.session is None
            turn = turns.observe(event)
            if first:
                if turns.session is None:
                    print('暂无带新鲜实测反馈的六轴屏幕会话，未更改显示设置。')
                    return 0
                label = '指定显示器 '+args.output if args.apply else '仅预览'
                print(f'{label} · 当前已完成 {turns.last} 次到位，仅读取启动后的新事件', flush=True)
            if turn is not None and time.monotonic()-start < .3:
                degree = (turn*(args.positive or 90)) % 360
                print(f'J6 到位 · 方向 {turn:+d} · 目标桌面角度 {degree}°', flush=True)
                if args.apply:
                    apply(args.backend, args.output, degree)
            if not args.watch:
                return 0
            time.sleep(.12)
    except KeyboardInterrupt:
        return 0
    except (OSError, http.client.HTTPException, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f'方向监听已停止，{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
