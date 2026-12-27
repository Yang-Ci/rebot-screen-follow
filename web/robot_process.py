"""Own one local controller process; never opens CAN or accepts shell commands."""
import os
import sys
import secrets
import signal
import subprocess
import threading
import time
import json
import math
from pathlib import Path

from host_runtime import WINDOWS, arm_env, arm_python, session_options
from live_telemetry import LiveTelemetryReceiver
from thermal_events import ThermalEvents

_LOCAL = object()
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))
from home_manager import HomeManager
from robot_follow.configuration.home_snapshot import read_home_snapshot
from robot_follow.runtime.process_lock import exclusive_lock
from robot_follow.runtime.screen_jog import DEFAULT_JOG_SPEED_CM_S, DISTANCE_TARGETS_CM, ScreenJog, validate_jog_speed_cm_s
from robot_follow.runtime.windows_control import WindowsControl


def validate_motion_settings(settings):
    """Reject missing, non-numeric and out-of-range values before any robot action."""
    if not isinstance(settings, dict) or set(settings) != {'gain', 'gain_x', 'max_vel'}:
        raise ValueError('请完整填写跟随增益、水平增益和最大速度')
    limits = {'gain': (3.5, '跟随增益'), 'gain_x': (2.5, '水平增益'),
              'max_vel': (0.70, '最大速度')}
    result = {}
    for key, (maximum, label) in limits.items():
        value = settings[key]
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not 0 < value <= maximum or not math.isfinite(value)):
            raise ValueError(f'{label}必须大于 0 且不超过 {maximum}')
        result[key] = float(value)
    return result


def speed_presets(project):
    """Read the same base and camera profiles used by the controller."""
    import yaml
    follow = {'gain': 2.5, 'gain_x': 1.8, 'max_vel': 0.30}
    for name in ('follow.yaml', 'follow_gemini336.yaml'):
        path = Path(project) / 'config' / name
        if not path.exists() and name == 'follow.yaml':
            continue
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        if not isinstance(data, dict) or not isinstance(data.get('follow', {}), dict):
            raise ValueError(f'{name} 跟随配置无效')
        follow.update(data.get('follow', {}))
    configured = validate_motion_settings({key: follow[key] for key in ('gain', 'gain_x', 'max_vel')})
    return {'slow': {'gain': 1.5, 'gain_x': 1.5, 'max_vel': 0.10},
            'medium': {'gain': 1.9, 'gain_x': 1.9, 'max_vel': 0.25},
            'configured': configured}


class RobotProcess:
    def __init__(self, project):
        self.project = Path(project).absolute()
        self.homes = HomeManager(self.project)
        self.lock = threading.Lock()
        self.process = None
        self.ready_path = None
        self.preview_path = None
        self.stopping = False
        self.log_path = None
        self.thermal_events = ThermalEvents()
        self.started_at = None
        self.ended_at = None
        self.lock_file = None
        self.preview_process = None
        self.preview_serial = None
        self.camera_lock = None
        self.telemetry = None
        self.motion_settings = None
        self.speed_mode = None
        self.camera_fps = None
        self.camera_model = None
        self.compliant_follow = False
        self.screen_follow = False
        self.screen_center = False
        self.face_trigger_deg = 12
        self.jog_speed_cm_s = DEFAULT_JOG_SPEED_CM_S
        self.stationary_joint_hold = None
        self.process_mode = None
        self.home_save = None
        self.gravity_save_lock = threading.Lock()
        self.jog_stamp = 0
        self.follow_stamp = 0
        self.windows_control = None

    def cameras(self):
        python = arm_python(self.project)
        try:
            result = subprocess.run([str(python), str(self.project / 'web/camera_preview_process.py'), '--list'],
                                    env=arm_env(), encoding='utf-8', errors='replace',
                                    capture_output=True, timeout=8, check=True)
            for line in result.stdout.splitlines():
                if line.startswith('CAMERA_ERROR='):
                    raise RuntimeError('无法列出 D435i 相机，' + line.split('=', 1)[1][:240])
            line = next(line for line in result.stdout.splitlines() if line.startswith('CAMERA_LIST='))
            return json.loads(line.split('=', 1)[1])
        except (OSError, subprocess.SubprocessError, StopIteration, ValueError) as exc:
            raise RuntimeError(f'无法列出相机: {exc}') from exc

    def _camera_lock(self):
        if self.camera_lock is None:
            (self.project / 'logs').mkdir(exist_ok=True)
            self.camera_lock = exclusive_lock(self.project / 'logs/.web_camera.lock', '相机正在被其他网页会话使用')

    def _unlock_camera(self):
        if self.camera_lock:
            self.camera_lock.close()
            self.camera_lock = None

    def _clear_preview(self):
        if self.preview_path:
            for suffix in ('', '.tmp', '.fps', '.fps.tmp', '.stop'):
                try:
                    Path(str(self.preview_path) + suffix).unlink(missing_ok=True)
                except OSError:
                    pass

    def _stop_preview(self, release=True):
        if self.preview_process is not None:
            if self.preview_process.poll() is None:
                if WINDOWS:
                    Path(str(self.preview_path) + '.stop').touch()
                else:
                    self.preview_process.terminate()
                try:
                    self.preview_process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    raise RuntimeError('相机预览尚未释放，请稍后重试')
            self.preview_process = None
        self._clear_preview()
        if release:
            self._unlock_camera()

    def preview_start(self, serial):
        if not isinstance(serial, str) or not serial or len(serial) > 128:
            raise ValueError('请选择相机')
        selected = next((item for item in self.cameras() if item['serial'] == serial), None)
        if selected is None:
            raise ValueError('所选相机不在线，请刷新列表')
        model = selected.get('model', 'gemini336')
        with self.lock:
            if self._running() or self._other_controller():
                raise RuntimeError('跟随程序正在使用相机')
            self._stop_preview()
            self._camera_lock()
            self.preview_serial = serial
            self.preview_path = self.project / 'logs' / f'.web_preview_{secrets.token_hex(12)}.jpg'
            try:
                self.preview_process = subprocess.Popen(
                    [str(arm_python(self.project)), '-u',
                     str(self.project / 'web/camera_preview_process.py'), '--preview', serial, str(self.preview_path), model],
                    cwd=str(self.project), stdin=subprocess.DEVNULL,
                    env=arm_env(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **session_options())
            except BaseException:
                self._unlock_camera()
                raise
            return {'ok': True, 'message': '正在打开相机，不会连接机械臂'}

    def preview_stop(self):
        with self.lock:
            if self._running():
                raise RuntimeError('跟随程序正在使用相机，不能单独关闭')
            self._stop_preview()
            return {'ok': True, 'message': '相机预览已关闭'}

    def _running(self):
        running = self.process is not None and self.process.poll() is None
        if not running and self.process is not None and self.ended_at is None:
            self.ended_at = time.time()
            if getattr(self.process, "stdin", None):
                self.process.stdin.close()
            self._clear_preview()
            self._release_control()
        return running

    def _release_control(self):
        self._unlock_camera()
        if self.telemetry is not None:
            self.telemetry.close()
            self.telemetry = None
        if self.windows_control is not None:
            self.windows_control.close()
            self.windows_control = None
        if self.lock_file is not None:
            self.lock_file.close()
            self.lock_file = None

    def _launch(self, mode, args, screen_follow):
        """Both workers own one session, one controller lock and one telemetry channel."""
        python = arm_python(self.project)
        if not python.is_file():
            raise RuntimeError(f'未找到 {python}，请检查机械臂环境或 REBOT_PYTHON')
        gravity = mode == 'gravity'
        self._stop_preview(release=gravity)
        logs = self.project / 'logs'
        token = secrets.token_hex(12)
        try:
            logs.mkdir(exist_ok=True)
            if not gravity:
                self._camera_lock()
            busy = '已有控制程序或网页会话，不能重复占用 CAN'
            self.lock_file = exclusive_lock(logs / '.web_controller.lock', busy)
            if self._other_controller():
                raise RuntimeError(busy)
            try:
                self.telemetry = LiveTelemetryReceiver(token)
            except OSError as exc:
                # Teaching and screen controls require authenticated live
                # samples. Do not move to HOME if this channel is unavailable.
                if gravity or screen_follow:
                    raise RuntimeError('无法建立本机实时反馈通道，未启动机械臂') from exc
                self.telemetry = None  # Hand mode retains the CSV fallback.
            self.ready_path = logs / f'.web_ready_{token}'
            self.preview_path = None if gravity else logs / f'.web_preview_{token}.jpg'
            label = 'gravity' if gravity else 'controller'
            self.log_path = logs / f'web_{label}_{time.strftime("%Y%m%d_%H%M%S")}_{token[:6]}.log'
            env = arm_env()
            env['REBOT_WEB_READY_PATH'] = str(self.ready_path)
            if gravity:
                env['REBOT_GRAVITY_MODE'] = 'screen' if screen_follow else 'hand'
            else:
                env['REBOT_WEB_PREVIEW_PATH'] = str(self.preview_path)
                if self.preview_serial:
                    env['REBOT_CAMERA_SERIAL'] = self.preview_serial
            if self.telemetry is not None:
                env['REBOT_TELEMETRY_PORT'] = str(self.telemetry.port)
                env['REBOT_TELEMETRY_TOKEN'] = token
            options = session_options()
            stdin = subprocess.DEVNULL
            if WINDOWS:
                self.windows_control = WindowsControl(logs, token)
                env.update(self.windows_control.env)
            else:
                # A surviving worker retains the lock if the dashboard exits.
                fd = self.lock_file.fileno()
                env['REBOT_CONTROL_LOCK_FD'] = str(fd)
                options['pass_fds'] = (fd,)
                if not gravity and screen_follow:
                    stdin = subprocess.PIPE
            with self.log_path.open('w', encoding='utf-8') as output:
                started_at = time.time()
                self.process = subprocess.Popen(
                    [str(python), '-u', *args], cwd=str(self.project), env=env, stdin=stdin,
                    stdout=output, stderr=subprocess.STDOUT, **options)
        except BaseException:
            self._release_control()
            raise
        self.started_at = started_at
        self.ended_at = None
        self.jog_stamp = self.follow_stamp = 0
        self.process_mode = mode
        self.screen_follow = screen_follow
        self.stopping = False

    def _ready(self):
        if not self._running() or self.stopping or not self.ready_path:
            return False
        try:
            return int(self.ready_path.read_text().strip()) == self.process.pid
        except (OSError, ValueError):
            return False

    @staticmethod
    def _other_controller():
        # Avoid starting another copy against the same CAN bus. Other control
        # software must also be closed by the operator before initialization.
        if not sys.platform.startswith('linux'):
            # The worker and server locks cover hosts without procfs.
            return False
        for item in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                argv = item.read_bytes().split(b'\0')
                if any(Path(os.fsdecode(v)).name in ('palm_follow_grasp.py', 'gravity_home.py') for v in argv if v):
                    return True
            except (OSError, ValueError):
                continue
        return False

    def status(self):
        with self.lock:
            running = self._running()
            gravity_fault = False
            if running and self.process_mode == 'gravity' and self.ready_path:
                try:
                    marker = self.ready_path.read_text().strip()
                    gravity_fault = marker in (f'fault={self.process.pid}', f'stop_failed={self.process.pid}')
                    if self.stopping and marker == f'stop_failed={self.process.pid}':
                        self.stopping = False
                except OSError:
                    pass
            preview_running = self.preview_process is not None and self.preview_process.poll() is None
            preview_failed = self.preview_process is not None and not preview_running
            screen_session = running and self.process_mode == 'follow' and self.screen_follow
            return {'running': running, 'ready': self._ready(), 'stopping': self.stopping and running,
                    'thermal_event': self.thermal_events.read(self.log_path, running),
                    'zero_event': self.thermal_events.zero,
                    'process_mode': self.process_mode if running else None, 'gravity_fault': gravity_fault,
                    'home_save': dict(self.home_save) if self.home_save else None,
                    'motion_settings': self.motion_settings if running else None,
                    'speed_mode': self.speed_mode if running else None,
                    'camera_fps': self.camera_fps if running else None,
                    'camera_model': self.camera_model if screen_session else None,
                    'screen_follow': bool(running and self.screen_follow),
                    'screen_center': bool(screen_session and self.screen_center),
                    'face_trigger_deg': self.face_trigger_deg if screen_session else None,
                    'jog_speed_cm_s': self.jog_speed_cm_s if screen_session else None,
                    'vertical_jog_enabled': screen_session and not self.stopping,
                    'compliant_follow': bool(running and self.process_mode == 'follow' and self.compliant_follow),
                    'stationary_joint_hold': self.stationary_joint_hold if running else None,
                    'preview_running': preview_running, 'preview_failed': preview_failed,
                    'exit_code': None if self.process is None else self.process.poll(),
                    'started_at': self.started_at, 'ended_at': self.ended_at, 'log': self.log_path.name if self.log_path else None}

    def start(self, speed='medium', gripper=True, serial=None, motion=None, camera='gemini336',
              fps=None, stationary_joint_hold=None, home_profile=None, compliant_follow=False,
              screen_follow=False, face_trigger_deg=12, jog_speed_cm_s=DEFAULT_JOG_SPEED_CM_S, screen_center=False,
              home_revision=None):
        if home_profile is not None and not isinstance(home_profile, str):
            raise ValueError('HOME 选择无效')
        if speed not in ('slow', 'medium', 'configured') or type(gripper) is not bool:
            raise ValueError('无效的速度或夹爪选项')
        if camera not in ('gemini2', 'gemini305', 'gemini336', 'd435i'):
            raise ValueError('不支持的相机型号')
        if type(compliant_follow) is not bool:
            raise ValueError('柔顺跟随设置无效')
        if type(screen_follow) is not bool or (screen_follow and compliant_follow):
            raise ValueError('六轴屏幕跟随不能与柔顺跟随同时开启')
        if type(screen_center) is not bool or (screen_center and (not screen_follow or camera != 'd435i')):
            raise ValueError('屏幕中心补偿需要 D435i 六轴屏幕模式')
        if type(face_trigger_deg) not in (float, int) or not 6 <= face_trigger_deg <= 30:
            raise ValueError('屏幕启动偏角需要在 6–30° 之间')
        validate_jog_speed_cm_s(jog_speed_cm_s)
        if screen_follow:
            stationary_joint_hold = None
            motion = None
            speed = 'configured'
        if compliant_follow:
            stationary_joint_hold = False
        if stationary_joint_hold is not None and type(stationary_joint_hold) is not bool:
            raise ValueError('静止关节保持选项无效')
        if camera == 'gemini305' and fps is None:
            fps = 60
        if fps is not None and (camera != 'gemini305' or type(fps) is not int or fps not in (30, 60)):
            raise ValueError('Gemini 305 帧率仅支持 30 或 60 FPS')
        if serial is not None or camera != 'gemini336':
            available = self.cameras()
            matched = next((item for item in available if item.get('serial') == serial), None)
            if not matched or (matched.get('model') or ('gemini305' if 'gemini 305' in matched.get('name', '').lower() else 'gemini336')) != camera:
                raise ValueError('所选设备与相机型号不一致或已离线，请刷新相机列表')
        if motion is not None:
            motion = validate_motion_settings(motion)
        with self.lock:
            if self.home_save and self.home_save['state'] == 'returning':
                raise RuntimeError('HOME 保存和回零尚未完成')
            if self._running():
                raise RuntimeError('网页已启动真机程序')
            home_file = self.homes.checked_path(home_profile, home_revision) if home_profile else None
            if not home_file and home_revision is not None:
                home_file = self.project / 'config/home_pose.json'
                try:
                    read_home_snapshot(home_file, home_revision)
                except OSError as exc:
                    raise ValueError('默认 HOME 不可用，请刷新页面并选择已保存的起点') from exc
            if serial is not None:
                if not isinstance(serial, str) or not serial or len(serial) > 128:
                    raise ValueError('相机选择无效')
                self.preview_serial = serial
            args = [str(self.project / 'palm_follow_grasp.py'),
                    '--camera', camera, '--headless', '--web-control',
                    '--home-j34-tolerance', '3.5']
            if screen_follow:
                args += ['--screen-follow', '--face-trigger-deg', str(face_trigger_deg),
                         '--jog-speed-cm-s', str(jog_speed_cm_s), '--home-speed', '8']
                if screen_center:
                    args.append('--screen-center')
            if compliant_follow:
                args.append('--compliant-follow')
            if home_file is not None:
                args += ['--home-file', str(home_file)]
                if home_revision is not None:
                    args += ['--home-revision', home_revision]
            if fps is not None:
                args += ['--fps', str(fps)]
            if stationary_joint_hold is not None:
                args.append('--stationary-joint-hold' if stationary_joint_hold else '--no-stationary-joint-hold')
            if not screen_follow and not gripper:
                args += ['--no-gripper', '--keep-gripper-position']
            if motion is not None:
                args += ['--gain', str(motion['gain']), '--gain-x', str(motion['gain_x']),
                         '--max-vel', str(motion['max_vel'])]
            elif speed == 'slow':
                args += ['--gain', '1.5', '--gain-x', '1.5', '--max-vel', '0.10']
            elif speed == 'medium':
                args += ['--gain', '1.9', '--gain-x', '1.9', '--max-vel', '0.25']
            self._launch('follow', args, screen_follow)
            self.compliant_follow = compliant_follow
            self.face_trigger_deg = face_trigger_deg
            self.screen_center = screen_center
            self.jog_speed_cm_s = jog_speed_cm_s
            self.motion_settings = motion
            self.speed_mode = speed
            self.camera_fps = fps
            self.camera_model = camera
            self.stationary_joint_hold = (stationary_joint_hold if stationary_joint_hold is not None
                                          else camera in ('gemini305', 'gemini336'))
            if screen_follow:
                return {'ok': True, 'message': '六轴屏幕模式正在移动到 HOME，到位后按 R 启用人脸跟随'}
            return {'ok': True, 'message': '正在移动到 HOME；到位后等待按 R 或张开手掌 2 秒'}

    def start_gravity(self, *, screen_follow=False):
        if type(screen_follow) is not bool:
            raise ValueError('无效的示教模式')
        with self.lock:
            if self.home_save and self.home_save['state'] == 'returning':
                raise RuntimeError('HOME 保存和回零尚未完成')
            if self._running():
                raise RuntimeError('请先退出当前机械臂程序')
            self._launch('gravity', [str(self.project / 'tools/gravity_home.py')], screen_follow)
            self.compliant_follow = False
            self.motion_settings = self.speed_mode = self.camera_fps = self.stationary_joint_hold = None
            return {'ok': True, 'message': '正在启动重力示教；就绪后可轻推并填入实际角度'}

    def save_home(self, name, degrees):
        with self.lock:
            if self._running():
                raise RuntimeError('请先退出真机程序，再保存 HOME')
            return self.homes.validate(name, degrees, save=True)

    def _stable_gravity_pose(self, *, after=None):
        """Called under self.lock. Ignore queued pre-validation frames on recheck."""
        if self.process_mode != 'gravity' or not self._ready() or self.telemetry is None:
            raise RuntimeError('重力示教尚未就绪或正在退出')
        sample = self.telemetry.latest()
        if sample is None:
            if after is not None:
                return None
            raise RuntimeError('没有新鲜的实际关节反馈')
        row, age = sample
        if row.get('phase') != 'gravity' or row.get('servo_failed') == '1' or row.get('fb_valid') != '1':
            raise RuntimeError('示教实际反馈无效，未保存或请求回零')
        try:
            delay = float(row['fb_age_ms']) / 1000.
            q = [float(row[f'q_act_{i}']) for i in range(1, 7)]
            if after is not None:
                measured = float(row['host_time']) - delay
                if not math.isfinite(measured) or measured > time.monotonic():
                    raise ValueError
                if measured <= after:
                    return None
        except (KeyError, TypeError, ValueError) as exc:
            raise RuntimeError('实际关节反馈无效') from exc
        if not (0 <= delay <= .3 and 0 <= age <= .3 - delay and all(math.isfinite(x) for x in q)):
            raise RuntimeError('没有新鲜的实际反馈，未保存或请求回零')
        if row.get('home_ready') != '1' or row.get('gravity_state', 'LOCKED') != 'LOCKED':
            raise RuntimeError('姿态尚未锁定，请保持静止并等待新鲜的实际反馈')
        return [math.degrees(x) for x in q]

    def save_gravity_home(self, name, replace=False, *, started_at=_LOCAL):
        if (not isinstance(name, str) or not name.strip() or len(name.strip()) > 40
                or any(ord(char) < 32 for char in name) or type(replace) is not bool):
            raise ValueError('请输入有效的 HOME 名称')
        name = name.strip()
        if not self.gravity_save_lock.acquire(blocking=False):
            raise RuntimeError('正在校验示教姿态，请勿重复保存')
        try:
            with self.lock:
                self._check_session(started_at)
                if self.home_save and self.home_save['state'] == 'returning':
                    raise RuntimeError('HOME 保存和回零正在进行')
                if not replace and any(item['name'] == name for item in self.homes.list()):
                    raise ValueError('同名 HOME 已存在，请确认替换')
                degrees = self._stable_gravity_pose()
                process = self.process

            # Model validation starts a subprocess. Keep telemetry and manual
            # shutdown responsive while it runs, including on slow machines.
            self.homes.validate(name, degrees, save=False)
            checked_at = time.monotonic()
            deadline = checked_at + .3
            while True:
                with self.lock:
                    if self.process is not process or self.stopping:
                        raise RuntimeError('示教已退出或切换，本次姿态未保存')
                    current = self._stable_gravity_pose(after=checked_at)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise RuntimeError('校验后 300 ms 内未收到新的六轴实测反馈，未请求回零')
                    if current is not None:
                        if max(abs(a-b) for a, b in zip(current, degrees)) > .3:
                            raise RuntimeError('机械臂姿态已变化，请保持静止后重试')
                        return self._return_and_save(process, name, degrees)
                time.sleep(min(.01, remaining))
        finally:
            self.gravity_save_lock.release()

    def _return_and_save(self, process, name, degrees):
        """Called under self.lock immediately after confirming the same live session."""
        self._request_shutdown()
        self.home_save = {'state': 'returning', 'name': name}
        threading.Thread(target=self._finish_gravity_home,
                         args=(process, name, degrees), daemon=True).start()
        return {'ok': True, 'message': '已记录姿态，正在回零；完成后自动保存 HOME'}

    def _finish_gravity_home(self, process, name, degrees):
        while process.poll() is None:
            try:
                process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                with self.lock:
                    try: marker = self.ready_path.read_text().strip() if self.ready_path else ''
                    except OSError: marker = ''
                    if marker == f'stop_failed={process.pid}':
                        self.home_save = {'state': 'failed', 'error': '回零交接失败，姿态未保存；请扶持机械臂并检查急停和反馈'}
                        return
        try:
            log = self.log_path.read_text(encoding='utf-8', errors='replace') if self.log_path else ''
        except OSError:
            log = ''
        return_sent = ('Zero sent and hold complete' in log
                       and '[Return-to-zero error / 回零错误]' not in log
                       and '[zero] fault' not in log)
        if process.returncode != 0 or not return_sent:
            result = {'state': 'failed', 'error': '未确认回零指令完成，姿态未保存；请检查机械臂和程序信息'}
        else:
            try:
                saved = self.homes.validate(name, degrees, save=True)
                result = {'state': 'saved', **saved}
            except Exception as exc:
                result = {'state': 'failed', 'error': f'已回零，但 HOME 保存失败：{exc}'}
        with self.lock:
            self.home_save = result

    def live_telemetry(self):
        with self.lock:
            if not self._running() or self.telemetry is None:
                return None
            return self.telemetry.latest()

    def camera_frame(self):
        """Read the bytes and ID of the same frame, even across atomic replacements."""
        with self.lock:
            live = self._running() or (self.preview_process is not None and self.preview_process.poll() is None)
            if not live or not self.preview_path:
                return None
            try:
                with self.preview_path.open('rb') as source:
                    stat = os.fstat(source.fileno())
                    if time.time() - stat.st_mtime > 1.0:
                        return None
                    data = source.read()
            except OSError:
                return None
            rate_path = Path(str(self.preview_path) + '.fps')
            try:
                fps = float(rate_path.read_text(encoding='ascii')) if time.time() - rate_path.stat().st_mtime < 2 else None
            except (OSError, ValueError):
                fps = None
            return data, stat.st_mtime_ns, fps if fps is not None and 0 <= fps <= 240 else None

    def screen_jog(self, direction, started_at, stamp, begin=True):
        """One bounded translation heartbeat, subject to the same session and feedback checks."""
        if type(stamp) is not int:
            raise ValueError('无效的屏幕移动时间')
        return self._screen_key(ScreenJog.translation_code(direction, begin), started_at, stamp)

    def screen_roll(self, begin, started_at, stamp):
        if type(begin) is not bool or type(stamp) is not int:
            raise ValueError('无效的 J6 旋转指令')
        return self._screen_key(2 if begin else 3, started_at, stamp)

    def screen_face(self, face_id, started_at, stamp):
        """Select a current track, or 0 to restore automatic nearest-face selection."""
        if (type(face_id) is not int or not 0 <= face_id < ScreenJog.SELECT_FACE
                or type(stamp) is not int):
            raise ValueError('无效的人脸选择')
        return self._screen_key(ScreenJog.SELECT_FACE + face_id, started_at, stamp)

    def screen_orientation(self):
        """Only live session telemetry is eligible. Never infer a turn from an angle or CSV."""
        with self.lock:
            if not self._ready() or self.process_mode != 'follow' or not self.screen_follow:
                return {'session': None}
            response = {'session': self.started_at}
            try:
                row = self._require_screen_feedback(following=False)
                seq, turn = int(row['roll_seq']), int(row['display_turn'])
                age = time.monotonic() - float(row['roll_done_at'])
                if seq >= 0 and turn in (-1, 0, 1):
                    fresh = (seq > 0 and 0 <= age < .65 and row.get('following') == '1'
                             and not row.get('error') and row.get('motion_mode') not in ('rolling', 'roll_limit'))
                    response.update(sequence=seq, turn=turn, fresh=fresh)
            except (KeyError, TypeError, ValueError, RuntimeError, OverflowError):
                pass
            return response

    def screen_distance(self, target_cm, begin, started_at, stamp):
        if (type(stamp) is not int or type(begin) is not bool or type(target_cm) is not int
                or target_cm not in DISTANCE_TARGETS_CM):
            raise ValueError('调距目标或指令无效')
        return self._screen_key(target_cm if begin else target_cm+100, started_at, stamp)

    def _check_session(self, started_at):
        if started_at is not _LOCAL and (type(started_at) not in (float, int) or started_at != self.started_at):
            raise RuntimeError('控制会话已变更，请刷新页面')

    def _require_screen_feedback(self, *, following):
        sample = self.telemetry.latest() if self.telemetry else None
        if not sample:
            raise RuntimeError('等待实时关节反馈')
        row, age = sample
        try:
            delay = float(row['fb_age_ms']) / 1000.
        except (TypeError, ValueError, KeyError):
            delay = math.inf
        if (not 0 <= age <= .25 or not 0 <= delay <= .30 - age or row.get('fb_valid') != '1'
                or row.get('phase') or row.get('servo_failed') == '1'):
            raise RuntimeError('需要有效的实时关节反馈')
        if following and row.get('following') != '1':
            raise RuntimeError('需要先开始跟随')
        return row

    def _screen_key(self, code, started_at, stamp):
        with self.lock:
            self._check_session(started_at)
            if (not self._ready() or self.process_mode != 'follow' or not self.screen_follow
                    or (self.windows_control is None and not self.process.stdin)):
                raise RuntimeError('屏幕跟随会话不可用')
            age_ms = int(time.time()*1000) - stamp
            if stamp <= self.jog_stamp or not -30 <= age_ms < ScreenJog.lease_s * 1000:
                raise RuntimeError('键盘指令过期')
            if code >= ScreenJog.SELECT_FACE:
                row = self._require_screen_feedback(following=False)
                key = code-ScreenJog.SELECT_FACE
                if (row.get('hand_mode') != 'face' or (key and
                        (row.get('obs_stale') == '1' or str(key) not in row.get('face_ids', '').split(',')))):
                    raise RuntimeError('该人脸已离开画面或深度无效，请重新选择')
            elif code:
                row = self._require_screen_feedback(following=True)
                if code >= 50 and (self.camera_model != 'd435i' or row.get('hand_mode') != 'face'
                                   or row.get('visible') != '1' or row.get('obs_stale') != '0'
                                   or row.get('face_lock') in (None, '', '0')
                                   or row.get('face_lock') != row.get('face_id')):
                    raise RuntimeError('请先点选并锁定有深度的人脸')
            self.jog_stamp = stamp
            deadline = time.monotonic() + ScreenJog.lease_s - max(0, age_ms)/1000
            if self.windows_control is not None:
                self.windows_control.key(deadline, code)
            else:
                fd = self.process.stdin.fileno()
                os.set_blocking(fd, False)
                os.write(fd, ScreenJog.packet.pack(deadline, code))
            return {'ok': True}

    def follow(self, enabled, *, started_at=_LOCAL, stamp=None):
        if type(enabled) is not bool:
            raise ValueError('无效跟随状态')
        with self.lock:
            self._check_session(started_at)
            if self.process_mode == 'gravity':
                raise RuntimeError('重力示教期间不能启动跟随')
            if not self._ready():
                raise RuntimeError('真机程序尚未就绪或正在退出')
            if started_at is not _LOCAL:
                now = int(time.time()*1000)
                if enabled and (type(stamp) is not int or stamp <= self.follow_stamp or not -30 <= now-stamp < 500):
                    raise RuntimeError('开始请求已过期，请重新操作')
                # Always allow pause in the active session, even if feedback
                # is missing. Reject any older enable still in flight.
                self.follow_stamp = max(self.follow_stamp, stamp if enabled else now)
            if enabled and self.screen_follow:
                self._require_screen_feedback(following=False)
            if self.windows_control is not None:
                self.windows_control.follow(enabled)
            else:
                self.process.send_signal(signal.SIGUSR1 if enabled else signal.SIGUSR2)
            return {'ok': True, 'message': '已请求开始跟随' if enabled else '已请求暂停跟随'}

    def _request_shutdown(self):
        """Both manual shutdown and gravity save request the normal return path."""
        if self.process_mode == 'gravity' and self.ready_path:
            # A failed handoff can be retried. Don't let its old marker
            # cancel the new shutdown while the worker is still responding.
            self.ready_path.unlink(missing_ok=True)
        if self.windows_control is not None:
            self.windows_control.shutdown()
        else:
            self.process.send_signal(signal.SIGINT)
        self.stopping = True

    def shutdown(self, *, started_at=_LOCAL):
        with self.lock:
            self._check_session(started_at)
            if not self._running():
                raise RuntimeError('网页没有运行中的真机程序')
            if not self.stopping:
                self._request_shutdown()
            return {'ok': True, 'message': '已请求退出；程序将保持、回零并失能'}
