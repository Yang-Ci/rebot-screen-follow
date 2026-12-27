#!/usr/bin/env python3
"""Local dashboard. A separate controller process owns the CAN bus."""
import io
import json
import os
import sys
import atexit
import signal
import math
import time
import xml.etree.ElementTree as ET
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(1, str(PROJECT))
from robot_follow.configuration.joint_limits import j6_limits
from robot_follow.configuration.home_snapshot import read_home_snapshot
from robot_follow.configuration.screen_geometry import load_geometry
from robot_follow.presentation.frame_metadata import preview_boxes
from robot_follow.runtime.screen_jog import validate_jog_speed_cm_s
from host_runtime import face_model
from robot_process import RobotProcess, speed_presets, validate_motion_settings
from telemetry import read_latest_state, state_from_row

controller = RobotProcess(PROJECT)
ASSETS = PROJECT / 'assets'


def home_preview(degrees):
    """Convert saved encoder angles to model angles for a read-only preview."""
    if (not isinstance(degrees, list) or len(degrees) != 6
            or any(isinstance(x, bool) or not isinstance(x, (int, float))
                   or not math.isfinite(x) for x in degrees)):
        return None
    row = {'q_cmd_valid': '1', **{f'q_cmd_{i+1}': str(math.radians(value))
                                for i, value in enumerate(degrees)}}
    return state_from_row(PROJECT, row, 0).get('model_joints')


def homes_response():
    profiles = controller.homes.list()
    for profile in profiles:
        profile['model_joints'] = home_preview(profile['degrees'])
    default = None
    try:
        data, revision = read_home_snapshot(PROJECT / 'config/home_pose.json')
        radians = data['home_joint_pos']
        if isinstance(radians, list) and len(radians) == 6:
            degrees = [math.degrees(value) for value in radians]
            model = home_preview(degrees)
            if model is not None:
                default = {'name': '项目默认 HOME', 'degrees': degrees, 'model_joints': model, 'revision': revision}
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        pass
    # The dashboard runs outside the robot Python environment. Read the same
    # URDF bounds without loading Pinocchio or connecting the controller.
    limits = None
    try:
        path = os.path.expanduser(os.environ.get('REBOT_URDF_PATH',
            str(PROJECT / 'assets/robot/description/urdf/ReBot_Arm_RS.urdf')))
        joint = ET.parse(path).find("joint[@name='joint6']/limit")
        if joint is not None:
            calibration = json.loads((PROJECT / 'config/joint_offset.json').read_text(encoding='utf-8'))
            values = j6_limits(calibration, float(joint.attrib['lower']), float(joint.attrib['upper']))
            limits = [math.degrees(v) for v in values]
    except (OSError, ValueError, TypeError, KeyError, ET.ParseError):
        pass
    return {'profiles': profiles, 'default': default, 'j6_limits_deg': limits}


def latest_state():
    sample = controller.live_telemetry()
    if sample is not None:
        row, age = sample
        return state_from_row(PROJECT, row, age)
    if controller.status().get('process_mode') == 'gravity':
        return {'online': False, 'reason': '重力示教实时反馈不可用'}
    return read_latest_state(PROJECT, controller)


def controller_status():
    state = controller.status()
    # A display-only reference, never a feedback sample or a HOME target.
    state['zero_model_joints'] = home_preview([0.] * 6)
    try:
        state['screen_geometry'] = load_geometry(PROJECT)
    except (OSError, ValueError) as exc:
        state['screen_geometry'] = None
        state['screen_geometry_error'] = '无法读取屏幕安装参数，请检查 config/screen_geometry 配置。' + str(exc)[:120]
    try:
        state['screen_payload'] = json.loads((PROJECT / 'config/screen_payload.json').read_text(encoding='utf-8'))
    except (ValueError, OSError):
        state['screen_payload'] = None
    if not state['running'] and state['exit_code'] not in (None, 0) and controller.log_path:
        try:
            with controller.log_path.open('rb') as stream:
                stream.seek(max(0, controller.log_path.stat().st_size - 4000))
                state['error_log'] = stream.read().decode('utf-8', errors='replace')
                for line in reversed(state['error_log'].splitlines()):
                    if line.startswith('错误: '):
                        state['error_summary'] = line[len('错误: '):][:500]
                        break
        except OSError:
            pass
    return state


class Handler(SimpleHTTPRequestHandler):
    def log_request(self, code='-', size='-'):
        # A running dashboard polls these routes many times per second.
        # Preserve failures, actions and startup messages in the server log.
        if (self.command == 'GET' and code in (200, 204)
                and urlparse(self.path).path in ('/api/controller', '/api/state', '/api/camera.jpg',
                                                 '/api/screen/orientation')):
            return
        super().log_request(code, size)

    def translate_path(self, path):
        path = urlparse(path).path
        mappings = {'/assets/mediapipe/': ROOT / 'lib/mediapipe',
                    '/model/': PROJECT / 'models/wrist_camera',
                    '/assets/description/': ASSETS / 'robot/description',
                    '/assets/camera/': ASSETS / 'wrist-cameras'}
        for prefix, root in mappings.items():
            if path.startswith(prefix):
                target = (root / path[len(prefix):]).resolve()
                return str(target if target.is_relative_to(root) else ROOT / '__missing__')
        target = (ROOT / path.lstrip('/')).resolve()
        return str(target if target.is_relative_to(ROOT) else ROOT / '__missing__')

    def send_model(self, path):
        try:
            with path.open('rb') as source:
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Length', str(path.stat().st_size))
                self.end_headers()
                import shutil
                shutil.copyfileobj(source, self.wfile)
        except FileNotFoundError:
            self.send_error(404)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def send_json(self, status, payload):
        data = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        # Localhost binding plus exact Origin/Host and JSON prevent a remote
        # webpage from triggering robot operations via cross-origin requests.
        host = self.headers.get('Host', '')
        port = self.server.server_address[1]
        if (self.client_address[0] != '127.0.0.1'
                or host not in (f'127.0.0.1:{port}', f'localhost:{port}')
                or self.headers.get('Origin') != f'http://{host}'
                or self.headers.get_content_type() != 'application/json'):
            return self.send_json(403, {'error': '请求来源无效'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 1024:
                raise ValueError('请求长度无效')
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                raise ValueError('请求格式无效')
            path = urlparse(self.path).path
            if path == '/api/robot/start':
                if body.get('confirm_home') is not True:
                    raise ValueError('请先确认 HOME 路径、工作区和硬件急停')
                kwargs = {key: body[key] for key in ('speed', 'gripper', 'screen_follow', 'face_trigger_deg',
                                                      'screen_center') if key in body}
                if 'jog_speed_cm_s' in body:
                    kwargs['jog_speed_cm_s'] = validate_jog_speed_cm_s(body['jog_speed_cm_s'])
                if body.get('serial'):
                    kwargs['serial'] = body['serial']
                if 'camera' in body:
                    kwargs['camera'] = body['camera']
                if 'fps' in body:
                    kwargs['fps'] = body['fps']
                if 'compliant_follow' in body:
                    kwargs['compliant_follow'] = body['compliant_follow']
                if 'stationary_joint_hold' in body:
                    kwargs['stationary_joint_hold'] = body['stationary_joint_hold']
                if 'home_profile' in body:
                    kwargs['home_profile'] = body['home_profile']
                    if body.get('screen_follow'):
                        if not isinstance(body.get('home_revision'), str) or not body['home_revision']:
                            raise ValueError('缺少 HOME 预览版本，请刷新页面并重新选择起点')
                        kwargs['home_revision'] = body['home_revision']
                if 'motion' in body:
                    kwargs['motion'] = validate_motion_settings(body['motion'])
                result = controller.start(**kwargs)
            elif path == '/api/robot/gravity/start':
                if body.get('confirm_workspace') is not True:
                    raise ValueError('请先确认工作区、安全支撑与硬件急停')
                if 'screen_follow' in body:
                    result = controller.start_gravity(screen_follow=body['screen_follow'])
                else:
                    result = controller.start_gravity()
            elif path == '/api/home/save':
                result = controller.save_home(body.get('name'), body.get('degrees'))
            elif path == '/api/home/travel':
                if controller.status()['running']:
                    raise RuntimeError('请在初始化前预估起点行程')
                result = controller.homes.travel(body.get('home_profile'),
                                                 validate_jog_speed_cm_s(body.get('jog_speed_cm_s')),
                                                 body.get('home_revision'))
            elif path == '/api/home/gravity-save':
                result = controller.save_gravity_home(body.get('name'), body.get('replace', False),
                                                      started_at=body.get('started_at'))
            elif path == '/api/camera/start':
                result = controller.preview_start(body.get('serial'))
            elif path == '/api/camera/stop':
                result = controller.preview_stop()
            elif path == '/api/robot/screen-jog':
                result = controller.screen_jog(body.get('direction'), body.get('started_at'),
                                               body.get('stamp'), begin=body.get('begin'))
            elif path == '/api/robot/screen-roll':
                result = controller.screen_roll(body.get('begin'), body.get('started_at'), body.get('stamp'))
            elif path == '/api/robot/screen-face':
                result = controller.screen_face(body.get('face_id'), body.get('started_at'), body.get('stamp'))
            elif path == '/api/robot/screen-distance':
                result = controller.screen_distance(body.get('target_cm'), body.get('begin'),
                                                    body.get('started_at'), body.get('stamp'))
            elif path == '/api/robot/follow':
                result = controller.follow(body.get('enabled'), started_at=body.get('started_at'),
                                           stamp=body.get('stamp'))
            elif path == '/api/robot/shutdown':
                result = controller.shutdown(started_at=body.get('started_at'))
            else:
                return self.send_json(404, {'error': '未知操作'})
            return self.send_json(200, result)
        except (ValueError, json.JSONDecodeError) as exc:
            return self.send_json(400, {'error': str(exc)})
        except (RuntimeError, OSError) as exc:
            return self.send_json(409, {'error': str(exc)})

    def do_GET(self):
        if urlparse(self.path).path == '/api/screen/orientation':
            return self.send_json(200, controller.screen_orientation())
        if urlparse(self.path).path == '/api/home':
            return self.send_json(200, homes_response())
        if urlparse(self.path).path == '/api/robot/presets':
            try:
                return self.send_json(200, {'presets': speed_presets(PROJECT)})
            except Exception as exc:
                return self.send_json(503, {'error': f'无法读取速度配置: {exc}'})
        if urlparse(self.path).path == '/api/cameras':
            try:
                return self.send_json(200, {'cameras': controller.cameras()})
            except RuntimeError as exc:
                return self.send_json(503, {'error': str(exc)})
        if urlparse(self.path).path == '/api/camera.jpg':
            frame = controller.camera_frame()
            if frame is None:
                self.send_response(204)
                self.end_headers()
                return
            data, frame_id, capture_fps = frame
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            if frame_id is not None:
                self.send_header('X-Frame-Id', str(frame_id))
            boxes = preview_boxes(data, time.monotonic())
            if boxes is not None:
                self.send_header('X-Face-Boxes', boxes)
            if capture_fps is not None:
                self.send_header('X-Capture-Fps', str(capture_fps))
            self.end_headers()
            self.wfile.write(data)
            return
        if urlparse(self.path).path == '/api/controller':
            return self.send_json(200, controller_status())
        if urlparse(self.path).path == '/assets/hand_landmarker.task':
            return self.send_model(PROJECT / 'config/hand_landmarker.task')
        path = urlparse(self.path).path
        if path in ('/assets/face_detection_short_range.tflite',
                    '/assets/face_detection_full_range_sparse.tflite'):
            model = face_model(PROJECT, Path(path).name)
            if model is None:
                return self.send_error(404, 'Run python tools/install_models.py --only browser')
            return self.send_model(model)
        if urlparse(self.path).path == '/api/state':
            data = json.dumps(latest_state(), ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            super().do_GET()


if __name__ == '__main__':
    port = int(os.environ.get('PORT', '8765'))
    print(f'控制台: http://127.0.0.1:{port}  |  模型来源: {ASSETS}', flush=True)
    def cleanup():
        if controller.status()['running']:
            try:
                controller.shutdown()
            except (OSError, RuntimeError):
                pass
        try:
            controller.preview_stop()
        except (OSError, RuntimeError):
            pass
    atexit.register(cleanup)
    signal.signal(signal.SIGTERM, lambda _sig, _frame: sys.exit(0))
    ThreadingHTTPServer(('127.0.0.1', port), Handler).serve_forever()
