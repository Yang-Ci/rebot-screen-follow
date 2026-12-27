#!/usr/bin/env python3
"""Exercise web-managed process lifecycle without opening CAN or a camera."""
import importlib.util
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import socket
import sys
import tempfile
import unittest
import time
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'web'))
from host_runtime import WINDOWS, arm_env, arm_python, face_model
from robot_process import RobotProcess, speed_presets, validate_motion_settings


class FakeProcess:
    pid = 12345
    def __init__(self, *args, **kwargs):
        self.args = args[0]
        self.kwargs = kwargs
        self.signals = []
        self.returncode = None
    def poll(self):
        return self.returncode
    def send_signal(self, sig):
        self.signals.append(sig)
    def terminate(self):
        self.signals.append(signal.SIGTERM)
        self.returncode = 0
    def wait(self, timeout=None):
        return self.returncode


class RobotProcessTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.project = Path(self.tmp.name)
        env = mock.patch.dict(os.environ, REBOT_PYTHON='')
        env.start()
        self.addCleanup(env.stop)
        python = arm_python(self.project)
        python.parent.mkdir(parents=True)
        python.touch()
        self.channel = mock.Mock(env={'REBOT_WINDOWS_CONTROL_PORT': '1'})
        channel = mock.patch('robot_process.WindowsControl', return_value=self.channel)
        channel.start()
        self.addCleanup(channel.stop)
        self.robot = RobotProcess(self.project)
        self.other = mock.patch.object(self.robot, '_other_controller', return_value=False)
        self.other.start()
        self.popen = mock.patch('robot_process.subprocess.Popen', side_effect=FakeProcess)
        self.popen.start()
    def tearDown(self):
        if self.robot.process is not None:
            self.robot.process.returncode = 0
            self.robot.status()
        self.popen.stop(); self.other.stop(); self.tmp.cleanup()

    def test_controller_python_and_mediapipe_locations(self):
        for windows, exe, directory in [(False, 'bin/python', 'lib/python3.11/site-packages'),
                                        (True, 'Scripts/python.exe', 'Lib/site-packages')]:
            with self.subTest(exe=exe), mock.patch('host_runtime.WINDOWS', windows):
                self.assertEqual(arm_python(self.project), self.project / '.venv-arm' / exe)
                path = self.project / ('自定义 ' + exe.split('/')[0]) / exe
                with mock.patch.dict(os.environ, REBOT_PYTHON=str(path)):
                    self.assertEqual(arm_python(self.project), path)
                    model = path.parent.parent / directory / 'mediapipe/modules/face_detection/face.tflite'
                    model.parent.mkdir(parents=True)
                    model.touch()
                    self.assertEqual(face_model(self.project, model.name), model)
                    self.assertIsNone(face_model(self.project, 'missing.tflite'))
        with mock.patch.dict(os.environ, REBOT_WINDOWS_CONTROL_PORT='1', REBOT_CONTROL_LOCK_FD='2'):
            env = arm_env()
            self.assertNotIn('REBOT_WINDOWS_CONTROL_PORT', env)
            self.assertNotIn('REBOT_CONTROL_LOCK_FD', env)
            self.assertEqual(env['PYTHONUTF8'], '1')

    def test_camera_and_home_subprocess_share_utf8_override(self):
        path = str(self.project / '自定义 Python')
        with mock.patch.dict(os.environ, REBOT_PYTHON=path), mock.patch('robot_process.subprocess.run') as run:
            run.return_value.stdout = 'CAMERA_ERROR=无法加载 D435i 依赖'
            with self.assertRaisesRegex(RuntimeError, '无法加载 D435i 依赖'):
                self.robot.cameras()
            self.assertEqual(run.call_args.args[0][0], path)
            self.assertEqual(run.call_args.kwargs['encoding'], 'utf-8')
            run.return_value = subprocess.CompletedProcess([], 0, stdout='HOME_JSON={"name":"横屏"}')
            self.assertEqual(self.robot.homes.validate('横屏', [0]*6, save=False), {'name': '横屏'})
            self.assertEqual(run.call_args.args[0][0], path)
            self.assertEqual(run.call_args.kwargs['env']['PYTHONIOENCODING'], 'utf-8')

    @mock.patch('robot_process.WINDOWS', True)
    def test_windows_commands_do_not_require_signals_or_pipe(self):
        self.robot.start(screen_follow=True)
        proc = self.robot.process
        self.assertNotIn('pass_fds', proc.kwargs)
        self.assertNotIn('REBOT_CONTROL_LOCK_FD', proc.kwargs['env'])
        self.assertEqual(proc.kwargs['stdin'], subprocess.DEVNULL)
        self.assertEqual(proc.kwargs['env']['REBOT_WINDOWS_CONTROL_PORT'], '1')
        self.robot.ready_path.write_text(str(proc.pid))
        start = self.robot.started_at
        stamp = int(time.time()*1000)
        row = {'following': '1', 'fb_valid': '1', 'fb_age_ms': '10'}
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=(row, .01)):
            self.robot.follow(True, started_at=start, stamp=stamp)
            for index, direction in enumerate((1, 1, 0, -1, -1, 0, 5, 5, 0, -5, -5, 0)):
                self.robot.screen_jog(direction, start, stamp+index, begin=index % 3 == 0)
            self.robot.screen_roll(True, start, stamp+12)
            self.robot.screen_roll(False, start, stamp+13)
        self.robot.follow(False, started_at=start, stamp=stamp)
        self.assertEqual([args.args[1] for args in self.channel.key.call_args_list],
                         [1, 4, 0, -1, -4, 0, 5, 6, 0, -5, -6, 0, 2, 3])
        self.assertEqual(self.channel.follow.call_args_list, [mock.call(True),mock.call(False)])
        self.robot.shutdown(started_at=start)
        self.channel.shutdown.assert_called_once()
        self.assertFalse(proc.signals)
        proc.returncode = 0
        self.robot.status()
        self.channel.close.assert_called_once()

    @mock.patch('robot_process.WINDOWS', True)
    def test_screen_face_and_distance_require_same_session_fresh_data_and_lock(self):
        from robot_follow.runtime.screen_jog import ScreenJog
        with mock.patch.object(self.robot, 'cameras', return_value=[dict(serial='test',model='d435i')]):
            self.robot.start(screen_follow=True, camera='d435i', serial='test', screen_center=True)
        self.assertIn('--screen-center', self.robot.process.args)
        self.robot.ready_path.write_text(str(self.robot.process.pid))
        start, stamp = self.robot.started_at, int(time.time()*1000)
        row = {'following': '0', 'fb_valid': '1', 'fb_age_ms': '10', 'face_ids': '8,15',
               'hand_mode': 'face', 'visible': '1', 'obs_stale': '0', 'face_id': '8', 'face_lock': '0'}
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=(row, .01)):
            for bad in (-1, True, 1.2, '8', ScreenJog.SELECT_FACE):
                with self.assertRaises(ValueError):
                    self.robot.screen_face(bad, start, stamp)
            for bad in (True, 1, 60., '60', 95):
                with self.assertRaises(ValueError):
                    self.robot.screen_distance(bad, True, start, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_face(8, start - 1, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_face(5, start, stamp)
            self.robot.screen_face(8, start, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_distance(60, True, start, stamp+1)
            row['following'] = '1'
            with self.assertRaises(RuntimeError):
                self.robot.screen_distance(60, True, start, stamp+1)
            row['face_lock'] = '8'
            for bad in (dict(fb_valid='0'), dict(visible='0'), dict(obs_stale='1'),
                        dict(face_id='15'), dict(hand_mode='missing')):
                with mock.patch.dict(row, bad), self.assertRaises(RuntimeError):
                    self.robot.screen_distance(60, True, start, stamp+1)
            self.robot.screen_distance(60, True, start, stamp+1)
            self.robot.screen_distance(60, False, start, stamp+2)
            self.robot.screen_jog(0, start, stamp+3)
            row['obs_stale'] = '1'
            with self.assertRaises(RuntimeError):
                self.robot.screen_face(15, start, stamp+4)
            self.robot.screen_face(0, start, stamp+4)
            self.assertEqual([c.args[1] for c in self.channel.key.call_args_list],
                             [ScreenJog.SELECT_FACE+8, 60, 160, 0, ScreenJog.SELECT_FACE])

    @mock.patch('robot_process.WINDOWS', True)
    def test_orientation_endpoint_never_uses_stale_or_unconfirmed_turns(self):
        self.assertIsNone(self.robot.screen_orientation()['session'])
        self.robot.start(screen_follow=True)
        self.robot.ready_path.write_text(str(self.robot.process.pid))
        row = dict(following='1', fb_valid='1', fb_age_ms='6', roll_seq='1',
                   display_turn='-1', roll_done_at=str(time.monotonic()), motion_mode='roll_done')
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=(row, .02)):
            self.assertEqual(self.robot.screen_orientation(),
                             dict(session=self.robot.started_at, sequence=1, turn=-1, fresh=True))
            for invalid in (dict(roll_done_at='nan'),dict(roll_done_at=str(time.monotonic()-1)),
                            dict(motion_mode='rolling'),dict(error='暂停'),dict(following='0'),
                            dict(fb_valid='0'),dict(display_turn='2')):
                with mock.patch.dict(row, invalid):
                    self.assertFalse(self.robot.screen_orientation().get('fresh'))

    @mock.patch('robot_process.WINDOWS', True)
    def test_gravity_windows_retry_and_launch_rollback(self):
        with mock.patch('robot_process.subprocess.Popen', side_effect=OSError('worker failed')):
            with self.assertRaises(OSError):
                self.robot.start(screen_follow=True)
        self.channel.close.assert_called_once()
        self.assertIsNone(self.robot.camera_lock)
        self.assertIsNone(self.robot.lock_file)
        self.assertIsNone(self.robot.telemetry)
        self.robot.start_gravity(screen_follow=True)
        self.assertNotIn('pass_fds', self.robot.process.kwargs)
        self.channel.shutdown.side_effect = [RuntimeError('disconnected'), None]
        with self.assertRaises(RuntimeError):
            self.robot.shutdown()
        self.assertFalse(self.robot.status()['stopping'])
        self.robot.shutdown()
        self.assertTrue(self.robot.status()['stopping'])
        self.assertFalse(self.robot.process.signals)

    @mock.patch('robot_process.WINDOWS', True)
    def test_session_guard_feedback_dropout_and_late_enable(self):
        self.robot.start(screen_follow=True)
        self.robot.ready_path.write_text(str(self.robot.process.pid))
        start = self.robot.started_at
        stamp = int(time.time()*1000)
        for stale in (None, start - 1, True):
            with self.assertRaises(RuntimeError):
                self.robot.follow(False, started_at=stale, stamp=stamp)
            with self.assertRaises(RuntimeError):
                self.robot.shutdown(started_at=stale)
        self.channel.shutdown.assert_not_called()
        row = dict(following='1', fb_valid='1', fb_age_ms='10')
        for update in [dict(fb_valid='0'), dict(fb_age_ms='-1'), dict(fb_age_ms='NaN'),
                       dict(fb_age_ms='295'), dict(phase='return'), dict(servo_failed='1')]:
            with mock.patch.object(self.robot.telemetry, 'latest', return_value=({**row, **update}, .01)):
                with self.assertRaises(RuntimeError):
                    self.robot.follow(True)
                with self.assertRaises(RuntimeError):
                    self.robot.screen_jog(1, start, stamp)
                with self.assertRaises(RuntimeError):
                    self.robot.screen_jog(-5, start, stamp)
        self.channel.follow.assert_not_called()
        self.channel.key.assert_not_called()
        self.robot.follow(False, started_at=start, stamp=stamp)
        self.channel.follow.assert_called_once_with(False)
        self.robot.screen_jog(0, start, stamp+1)
        self.assertEqual(self.channel.key.call_args.args[1], 0)
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=(row, .01)):
            with self.assertRaises(RuntimeError):
                self.robot.follow(True, started_at=start, stamp=stamp)
            with self.assertRaises(RuntimeError):
                self.robot.follow(True, started_at=start, stamp=stamp-550)
        self.channel.follow.assert_called_once()

    def test_key_renewal_requires_an_uninterrupted_press(self):
        from robot_follow.runtime.screen_jog import ScreenJog
        for code, renewal in [(1,4),(-1,-4),(2,3),(5,6),(-5,-6)]:
            with self.subTest(code=code):
                receive = mock.Mock()
                jog = ScreenJog(receive=receive)
                def read(now, command, enabled=True):
                    receive.return_value = ScreenJog.packet.pack(now + .19, command)
                    return jog.read(now, enabled)
                self.assertEqual(read(1., renewal), 0)
                self.assertEqual(read(2., code), code)
                self.assertEqual(read(2.15, renewal), code)
                self.assertEqual(read(2.30, renewal), code)
                self.assertEqual(read(2.31, renewal, False), 0)
                self.assertEqual(read(2.32, renewal), 0)
                self.assertEqual(read(2.40, code), code)
                self.assertEqual(read(2.61, renewal), 0)
                self.assertEqual(read(2.62, code), code)
                self.assertEqual(read(2.63, 0), 0)
                self.assertEqual(read(2.64, renewal), 0)

    def test_start_ready_follow_pause_shutdown(self):
        self.robot.start()
        process = self.robot.process
        self.assertIn('--web-control', process.args)
        self.assertNotIn('--jog-speed-cm-s', process.args)
        self.assertIsNone(self.robot.status()['jog_speed_cm_s'])
        self.assertFalse(self.robot.status()['vertical_jog_enabled'])
        self.assertNotIn('--web-auto-follow', process.args)
        self.assertEqual(process.args[process.args.index('--home-j34-tolerance') + 1], '3.5')
        self.assertEqual(process.kwargs['env']['REBOT_WEB_PREVIEW_PATH'], str(self.robot.preview_path))
        self.assertEqual(process.kwargs['env']['REBOT_TELEMETRY_PORT'], str(self.robot.telemetry.port))
        self.assertEqual(process.kwargs['env']['REBOT_TELEMETRY_TOKEN'], self.robot.telemetry.token)
        self.assertIsNone(self.robot.camera_frame())
        self.robot.preview_path.write_bytes(b'jpeg')
        self.assertEqual(self.robot.camera_frame(), (b'jpeg', self.robot.preview_path.stat().st_mtime_ns, None))
        os.utime(self.robot.preview_path, (time.time() - 2,) * 2)
        self.assertIsNone(self.robot.camera_frame())
        self.assertNotIn('--no-gripper', process.args)
        self.assertNotIn('--keep-gripper-position', process.args)
        self.assertEqual(process.args[process.args.index('--max-vel') + 1], '0.25')
        self.assertFalse(self.robot.status()['ready'])
        with self.assertRaises(RuntimeError): self.robot.follow(True)
        self.robot.ready_path.write_text(str(process.pid))
        self.assertTrue(self.robot.status()['ready'])
        self.robot.follow(True); self.robot.follow(True); self.robot.follow(False)
        if WINDOWS:
            self.assertEqual(self.channel.follow.call_args_list, [mock.call(True), mock.call(True), mock.call(False)])
        else:
            self.assertEqual(process.signals, [signal.SIGUSR1, signal.SIGUSR1, signal.SIGUSR2])
        self.robot.shutdown(); self.robot.shutdown()
        if WINDOWS:
            self.channel.shutdown.assert_called_once()
        else:
            self.assertEqual(process.signals[-1], signal.SIGINT)
            self.assertEqual(process.signals.count(signal.SIGINT), 1)
        self.assertFalse(self.robot.status()['ready'])
        with self.assertRaises(RuntimeError): self.robot.follow(True)
        process.returncode = 0
        self.assertFalse(self.robot.status()['running'])
        self.assertIsNone(self.robot.telemetry)
        self.assertFalse(self.robot.preview_path.exists())

    def test_six_axis_gravity_worker(self):
        with self.assertRaises(ValueError):
            self.robot.start_gravity(screen_follow=1)
        self.robot.start_gravity(screen_follow=True)
        self.assertEqual(self.robot.process.kwargs['env']['REBOT_GRAVITY_MODE'], 'screen')
        self.assertTrue(self.robot.status()['screen_follow'])
        self.assertEqual(self.robot.status()['process_mode'], 'gravity')
        self.assertIsNone(self.robot.status()['face_trigger_deg'])
        self.assertIsNone(self.robot.status()['jog_speed_cm_s'])
        self.assertFalse(self.robot.status()['vertical_jog_enabled'])

    def test_six_axis_screen_mode(self):
        for kwargs in [dict(screen_follow='yes'), dict(screen_follow=True, compliant_follow=True),
                       dict(face_trigger_deg=True), dict(face_trigger_deg=31)]:
            with self.assertRaises(ValueError):
                self.robot.start(**kwargs)
        self.robot.start(screen_follow=True, face_trigger_deg=16, gripper=False)
        args = self.robot.process.args
        self.assertIn('--screen-follow', args)
        self.assertEqual(args[args.index('--face-trigger-deg') + 1], '16')
        self.assertEqual(args[args.index('--jog-speed-cm-s') + 1], '8')
        self.assertEqual(self.robot.status()['jog_speed_cm_s'], 8)
        self.assertTrue(self.robot.status()['vertical_jog_enabled'])
        self.assertEqual(args[args.index('--home-speed') + 1], '8')
        self.assertNotIn('--keep-gripper-position', args)
        self.assertNotIn('--gain', args)
        self.assertTrue(self.robot.status()['screen_follow'])

    def test_screen_jog_speed_validated_before_camera_or_controller(self):
        with mock.patch.object(self.robot, 'cameras') as cameras:
            for speed in (True, False, None, '6', 0.99, 10.01, float('nan'), float('inf')):
                with self.subTest(speed=speed), self.assertRaises(ValueError):
                    self.robot.start(screen_follow=True, camera='d435i', jog_speed_cm_s=speed)
            cameras.assert_not_called()
        self.assertIsNone(self.robot.process)
        self.robot.start(screen_follow=True, jog_speed_cm_s=5.5)
        args = self.robot.process.args
        self.assertEqual(args[args.index('--jog-speed-cm-s') + 1], '5.5')
        self.assertEqual(self.robot.status()['jog_speed_cm_s'], 5.5)
        self.robot.shutdown()
        self.assertFalse(self.robot.status()['vertical_jog_enabled'])
        self.robot.process.returncode = 0
        self.assertIsNone(self.robot.status()['jog_speed_cm_s'])

    @unittest.skipIf(WINDOWS, 'POSIX stdin pipe')
    def test_screen_jog_session_direction_release_pause_and_expiration(self):
        from robot_follow.runtime.screen_jog import ScreenJog
        self.robot.start(screen_follow=True, gripper=False)
        proc = self.robot.process
        self.assertEqual(proc.kwargs['stdin'], -1)
        read_fd, write_fd = os.pipe()
        self.addCleanup(os.close, read_fd)
        proc.stdin = os.fdopen(write_fd, 'wb')
        self.addCleanup(proc.stdin.close)
        self.robot.ready_path.write_text(str(proc.pid))
        jog = ScreenJog(read_fd)
        start = self.robot.started_at
        stamp = int(time.time()*1000)
        with self.assertRaises(RuntimeError):
            self.robot.screen_jog(1, start, stamp)
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=({'following': '1', 'fb_valid': '1', 'fb_age_ms': '10'}, .01)):
            for invalid in (2, -2, 3, 4, -4, 6, -6, '1', True, None):
                with self.assertRaises(ValueError):
                    self.robot.screen_jog(invalid, start, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_jog(1, start-1, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_jog(1, start, stamp-300)
            self.robot.screen_jog(1, start, stamp)
            self.assertEqual(jog.read(time.monotonic(), True), 1)
            self.robot.screen_jog(0, start, stamp+1)
            with self.assertRaises(RuntimeError):
                self.robot.screen_jog(1, start, stamp)
            self.assertEqual(jog.read(time.monotonic(), True), 0)
            self.robot.screen_jog(-1, start, stamp+2)
            self.assertEqual(jog.read(time.monotonic(), True), -1)
            self.assertEqual(jog.read(time.monotonic()+.21, True), 0)
            self.robot.screen_jog(1, start, stamp+3)
            self.assertEqual(jog.read(time.monotonic(), False), 0)
            self.assertEqual(jog.read(time.monotonic(), True), 0)
            self.robot.screen_jog(5, start, stamp+4)
            self.robot.screen_jog(5, start, stamp+5, begin=False)
            self.assertEqual(jog.read(time.monotonic(), True), 5)
            self.robot.screen_jog(-5, start, stamp+6, begin=False)
            self.assertEqual(jog.read(time.monotonic(), True), 0)
            self.robot.screen_jog(-5, start, stamp+7)
            self.assertEqual(jog.read(time.monotonic(), True), -5)
            self.robot.screen_jog(0, start, stamp+8, begin=None)
            self.assertEqual(jog.read(time.monotonic(), True), 0)

    @unittest.skipIf(WINDOWS, 'POSIX stdin pipe')
    def test_j6_renewal_cannot_start_or_restart_an_expired_turn(self):
        from robot_follow.runtime.screen_jog import ScreenJog
        self.robot.start(screen_follow=True, gripper=False)
        proc = self.robot.process
        read_fd, write_fd = os.pipe()
        self.addCleanup(os.close, read_fd)
        proc.stdin = os.fdopen(write_fd, 'wb')
        self.addCleanup(proc.stdin.close)
        self.robot.ready_path.write_text(str(proc.pid))
        jog = ScreenJog(read_fd)
        start = self.robot.started_at
        stamp = int(time.time()*1000)
        row = {'following': '1', 'fb_valid': '0', 'fb_age_ms': '10'}
        with mock.patch.object(self.robot.telemetry, 'latest', return_value=(row, .01)):
            with self.assertRaises(RuntimeError):
                self.robot.screen_roll(True, start, stamp)
            row['fb_valid'] = '1'
            with self.assertRaises(ValueError):
                self.robot.screen_roll(1, start, stamp)
            with self.assertRaises(RuntimeError):
                self.robot.screen_roll(True, start-1, stamp)
            self.robot.screen_roll(False, start, stamp)
            self.assertEqual(jog.read(time.monotonic(), True), 0)
            self.robot.screen_roll(True, start, stamp+1)
            self.robot.screen_roll(False, start, stamp+2)
            self.assertEqual(jog.read(time.monotonic(), True), 2)
            self.assertEqual(jog.read(time.monotonic()+.21, True), 0)
            self.robot.screen_roll(False, start, stamp+3)
            self.assertEqual(jog.read(time.monotonic(), True), 0)
            self.robot.screen_roll(True, start, stamp+4)
            self.assertEqual(jog.read(time.monotonic(), False), 0)
            self.robot.screen_roll(False, start, stamp+5)
            self.assertEqual(jog.read(time.monotonic(), True), 0)

    def test_compliance_is_opt_in_and_disables_position_lock(self):
        with self.assertRaises(ValueError):
            self.robot.start(compliant_follow='true')
        self.robot.start(compliant_follow=True, stationary_joint_hold=True)
        self.assertIn('--compliant-follow', self.robot.process.args)
        self.assertIn('--no-stationary-joint-hold', self.robot.process.args)
        self.assertTrue(self.robot.status()['compliant_follow'])

    def test_stationary_joint_hold_is_validated_forwarded_and_reported(self):
        for value, flag in [(True, '--stationary-joint-hold'), (False, '--no-stationary-joint-hold')]:
            with self.subTest(value=value):
                self.robot.start(stationary_joint_hold=value)
                self.assertIn(flag, self.robot.process.args)
                self.assertIs(self.robot.status()['stationary_joint_hold'], value)
                self.robot.process.returncode = 0
                self.robot.status()
                self.robot.process = None
        for invalid in ('false', 1, [], {}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.robot.start(stationary_joint_hold=invalid)
        self.assertIsNone(self.robot.process)

    def test_medium_sets_gain_speed_and_safe_home_speed(self):
        self.robot.start('medium', False)
        args = self.robot.process.args
        for flag, value in (('--gain', '1.9'), ('--gain-x', '1.9'),
                            ('--max-vel', '0.25')):
            self.assertEqual(args[args.index(flag) + 1], value)
        self.assertNotIn('--home-speed', args)  # Use the controller's shared HOME default.
        self.assertIn('--keep-gripper-position', args)

    def test_custom_motion_is_applied_and_cannot_be_changed_while_running(self):
        motion = {'gain': 1.8, 'gain_x': 1.7, 'max_vel': .2}
        self.robot.start('medium', False, motion=motion)
        args = self.robot.process.args
        for flag, value in (('--gain', '1.8'), ('--gain-x', '1.7'),
                            ('--max-vel', '0.2')):
            self.assertEqual(args[args.index(flag) + 1], value)
        self.assertNotIn('--home-speed', args)
        self.assertEqual(self.robot.status()['motion_settings'], motion)
        with self.assertRaises(RuntimeError):
            self.robot.start('medium', False, motion=motion)

    def test_invalid_custom_motion_never_starts_process(self):
        valid = {'gain': 1.9, 'gain_x': 1.9, 'max_vel': .25}
        invalid = [None, {}, {'gain': 1, 'gain_x': 1},
                   {**valid, 'gain': float('nan')}, {**valid, 'gain_x': float('inf')},
                   {**valid, 'gain': True}, {**valid, 'gain_x': 2.51},
                   {**valid, 'max_vel': 0}, {**valid, 'max_vel': .71},
                   {**valid, 'max_vel': '0.25'}, {**valid, 'extra': 1}]
        for motion in invalid:
            with self.subTest(motion=motion), self.assertRaises(ValueError):
                validate_motion_settings(motion)
        with self.assertRaises(ValueError):
            self.robot.start('medium', False, motion={**valid, 'max_vel': .71})
        self.assertIsNone(self.robot.process)

    def test_presets_follow_camera_profile_without_changing_them(self):
        config = self.project / 'config'
        config.mkdir()
        (config / 'follow.yaml').write_text('follow:\n  gain: 2.35\n  gain_x: 2.4\n  max_vel: 0.7\n')
        (config / 'follow_gemini336.yaml').write_text('follow:\n  gain: 2.1\n')
        presets = speed_presets(self.project)
        self.assertEqual(presets['configured'], {'gain': 2.1, 'gain_x': 2.4, 'max_vel': .7})
        self.assertEqual(presets['medium'], {'gain': 1.9, 'gain_x': 1.9, 'max_vel': .25})

    def test_guard_options_external_controller_and_duplicate_start(self):
        with self.assertRaises(ValueError): self.robot.start('invalid', False)
        with self.assertRaises(ValueError): self.robot.start('slow', 'false')
        with mock.patch.object(self.robot, '_other_controller', return_value=True):
            with self.assertRaises(RuntimeError): self.robot.start()
        self.robot.start('configured', True)
        self.assertNotIn('--no-gripper', self.robot.process.args)
        self.assertNotIn('--gain', self.robot.process.args)
        with self.assertRaises(RuntimeError): self.robot.start()
        self.robot.ready_path.write_text('999')
        self.assertFalse(self.robot.status()['ready'])

    def test_second_dashboard_cannot_start_same_robot(self):
        self.robot.start()
        second = RobotProcess(self.project)
        with mock.patch.object(second, '_other_controller', return_value=False):
            with self.assertRaises(RuntimeError): second.start()
        self.robot.process.returncode = 0
        self.robot.status()
        with mock.patch.object(second, '_other_controller', return_value=False):
            second.start()
        second.process.returncode = 0
        second.status()

    @mock.patch('robot_process.LiveTelemetryReceiver', side_effect=OSError('busy'))
    def test_missing_telemetry_prevents_screen_and_teaching_launch(self, receiver):
        with mock.patch('robot_process.subprocess.Popen') as spawn:
            for start in (self.robot.start, self.robot.start_gravity):
                with self.assertRaisesRegex(RuntimeError, '未启动机械臂'):
                    start(screen_follow=True)
                self.assertIsNone(self.robot.lock_file)
                self.assertIsNone(self.robot.camera_lock)
            spawn.assert_not_called()
        self.robot.start()
        self.assertIsNone(self.robot.telemetry)
        self.assertNotIn('REBOT_TELEMETRY_PORT', self.robot.process.kwargs['env'])

    @mock.patch('robot_process.WINDOWS', True)
    def test_windows_preview_requests_graceful_stop_before_releasing_camera(self):
        with mock.patch.object(self.robot, 'cameras', return_value=[dict(serial='cam',model='d435i')]):
            self.robot.preview_start('cam')
        preview = self.robot.preview_process
        marker = Path(str(self.robot.preview_path) + '.stop')
        def wait(timeout):
            self.assertTrue(marker.exists())
            self.assertIsNotNone(self.robot.camera_lock)
            preview.returncode = 0
        preview.wait = wait
        self.robot.preview_stop()
        self.assertFalse(preview.signals)
        self.assertFalse(marker.exists())
        self.assertIsNone(self.robot.camera_lock)

    def test_live_telemetry_is_bound_to_running_session(self):
        self.robot.start()
        token, port = self.robot.telemetry.token, self.robot.telemetry.port
        packet = {'token': token, 'row': {'host_time': str(time.monotonic())}}
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(json.dumps(packet).encode(), ('127.0.0.1', port))
        deadline = time.monotonic() + 1.0
        sample = None
        while sample is None and time.monotonic() < deadline:
            sample = self.robot.live_telemetry()
            if sample is None:
                time.sleep(.01)
        self.assertIsNotNone(sample)
        self.robot.process.returncode = 0
        self.assertIsNone(self.robot.live_telemetry())
        self.assertIsNone(self.robot.telemetry)

    def test_shutdown_during_startup_never_force_kills(self):
        self.robot.start()
        self.robot.shutdown()
        if WINDOWS:
            self.channel.shutdown.assert_called_once()
        else:
            self.assertEqual(self.robot.process.signals, [signal.SIGINT])
        self.assertTrue(self.robot.status()['stopping'])

    def test_selected_305_is_verified_and_passed_to_controller(self):
        with mock.patch.object(self.robot, 'cameras', return_value=[{'serial': '305', 'name': 'Orbbec Gemini 305'}]):
            with self.assertRaises(ValueError):
                self.robot.start(serial='other', camera='gemini305')
            self.assertIsNone(self.robot.process)
            with self.assertRaises(ValueError):
                self.robot.start(serial='305', camera='gemini305', fps=90)
            self.robot.start(serial='305', camera='gemini305', fps=60)
        args = self.robot.process.args
        self.assertEqual(args[args.index('--fps') + 1], '60')
        self.assertEqual(self.robot.status()['camera_fps'], 60)
        self.assertEqual(args[args.index('--camera') + 1], 'gemini305')
        self.assertEqual(self.robot.process.kwargs['env']['REBOT_CAMERA_SERIAL'], '305')

    def test_cameras_use_selected_device_without_hand_eye_file(self):
        for model in ('gemini2', 'd435i'):
            with self.subTest(model=model), mock.patch.object(self.robot, 'cameras', return_value=[{'serial': 'chosen', 'model': model}]):
                with self.assertRaises(ValueError):
                    self.robot.start(serial='other', camera=model)
                self.robot.start(serial='chosen', camera=model)
                self.assertEqual(self.robot.process.args[self.robot.process.args.index('--camera') + 1], model)
                self.robot.process.returncode = 0
                self.robot.status()
                self.robot.process = None

    def test_camera_preview_handoff_keeps_selected_camera(self):
        with mock.patch.object(self.robot, 'cameras', return_value=[{'serial': 'test336'}]):
            self.robot.preview_start('test336')
        preview = self.robot.preview_process
        self.assertTrue(self.robot.status()['preview_running'])
        self.robot.start()
        self.assertEqual(preview.signals, [] if WINDOWS else [signal.SIGTERM])
        self.assertEqual(self.robot.process.kwargs['env']['REBOT_CAMERA_SERIAL'], 'test336')
        self.assertFalse(self.robot.status()['preview_running'])
        with self.assertRaises(RuntimeError):
            self.robot.preview_stop()


class HttpSecurityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location('web_dashboard', ROOT / 'web/server.py')
        cls.web = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.web)

    def request(self, origin, host='127.0.0.1:8765', body=b'{"confirm_home":true}', content_type='application/json', path='/api/robot/start'):
        from email.message import Message
        handler = object.__new__(self.web.Handler)
        handler.headers = Message()
        handler.headers['Host'] = host
        if origin is not None: handler.headers['Origin'] = origin
        handler.headers['Content-Type'] = content_type
        handler.headers['Content-Length'] = str(len(body))
        handler.client_address = ('127.0.0.1', 1234)
        handler.server = type('Server', (), {'server_address': ('127.0.0.1', 8765)})()
        handler.path = path; handler.rfile = io.BytesIO(body)
        handler.send_json = mock.Mock()
        handler.do_POST()
        return handler.send_json.call_args.args

    def test_home_preview_uses_offsets_and_keeps_saved_pose_separate(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / 'config').mkdir()
            (project / 'config/joint_offset.json').write_text(json.dumps({'joint_offset_rad': [0.1]*6}))
            (project / 'config/home_pose.json').write_text(json.dumps({'home_joint_pos': [0.2]*6}))
            saved = [{'id': 'a'*64, 'name': '桌面', 'degrees': [0.]*6}]
            with mock.patch.object(self.web, 'PROJECT', project), \
                    mock.patch.object(self.web.controller.homes, 'list', return_value=saved):
                result = self.web.homes_response()
                self.assertAlmostEqual(result['default']['model_joints'][0], .3)
                self.assertAlmostEqual(result['profiles'][0]['model_joints'][0], .1)
                self.assertEqual(result['profiles'][0]['degrees'], [0.]*6)

    def test_origin_and_content_type_guard(self):
        with mock.patch.object(self.web.controller, 'start', return_value={'ok': True}) as start:
            self.assertEqual(self.request('https://attacker.example')[0], 403)
            self.assertEqual(self.request(None)[0], 403)
            self.assertEqual(self.request('http://127.0.0.1:8765', content_type='text/plain')[0], 403)
            start.assert_not_called()
            self.assertEqual(self.request('http://127.0.0.1:8765')[0], 200)
            start.assert_called_once_with()

    def test_motion_validation_before_start(self):
        with mock.patch.object(self.web.controller, 'start', return_value={'ok': True}) as start:
            for confirmation in (None, False, 1, 'true'):
                body = json.dumps({'confirm_home': confirmation}).encode()
                self.assertEqual(self.request('http://127.0.0.1:8765', body=body)[0], 400)
            for motion in (None, {}, {'gain': 1.9, 'gain_x': 1.9, 'max_vel': .71},
                           {'gain': True, 'gain_x': 1.9, 'max_vel': .25}):
                body = json.dumps({'confirm_home': True, 'motion': motion}).encode()
                self.assertEqual(self.request('http://127.0.0.1:8765', body=body)[0], 400)
            start.assert_not_called()
            body = json.dumps({'confirm_home': True, 'speed': 'medium', 'gripper': False,
                               'motion': {'gain': 1.9, 'gain_x': 1.9, 'max_vel': .25}}).encode()
            self.assertEqual(self.request('http://127.0.0.1:8765', body=body)[0], 200)
            self.assertEqual(start.call_args.kwargs['motion']['max_vel'], .25)
            self.assertIs(start.call_args.kwargs['gripper'], False)

    def test_gravity_requires_explicit_confirmation_and_local_origin(self):
        with mock.patch.object(self.web.controller, 'start_gravity', return_value={'ok': True}) as start:
            self.assertEqual(self.request('https://attacker.example', body=b'{"confirm_workspace":true}',
                                          path='/api/robot/gravity/start')[0], 403)
            for value in (None, False, 1, 'true'):
                body = json.dumps({'confirm_workspace': value}).encode()
                self.assertEqual(self.request('http://127.0.0.1:8765', body=body,
                                              path='/api/robot/gravity/start')[0], 400)
            start.assert_not_called()
            self.assertEqual(self.request('http://127.0.0.1:8765', body=b'{"confirm_workspace":true}',
                                          path='/api/robot/gravity/start')[0], 200)
            start.assert_called_once_with()

    def test_screen_speed_boundaries_and_type_before_start(self):
        def post(speed):
            body = dict(confirm_home=True, screen_follow=True, jog_speed_cm_s=speed)
            return self.request('http://127.0.0.1:8765', body=json.dumps(body).encode())[0]

        with mock.patch.object(self.web.controller, 'start', return_value={'ok': True}) as start:
            for speed in ('5', True, None, {}, [], .99, 10.01, float('nan'), float('inf')):
                self.assertEqual(post(speed), 400)
            start.assert_not_called()
            for speed in (1, 4.5, 8, 9, 10):
                self.assertEqual(post(speed), 200)
                start.assert_called_with(screen_follow=True, jog_speed_cm_s=speed)

    def test_named_screen_home_carries_the_preview_revision(self):
        origin = 'http://127.0.0.1:8765'
        body = dict(confirm_home=True, screen_follow=True, home_profile='a'*64)
        with mock.patch.object(self.web.controller, 'start', return_value={'ok': True}) as start:
            for missing in (None, False, ''):
                body['home_revision'] = missing
                self.assertEqual(self.request(origin, body=json.dumps(body).encode())[0], 400)
            start.assert_not_called()
            body['home_revision'] = 'b'*64
            self.assertEqual(self.request(origin, body=json.dumps(body).encode())[0], 200)
            start.assert_called_once_with(screen_follow=True, home_profile='a'*64, home_revision='b'*64)
        with mock.patch.object(self.web.controller, 'status', return_value=dict(running=False)), \
                mock.patch.object(self.web.controller.homes, 'travel', return_value={}) as travel:
            body['jog_speed_cm_s'] = 8
            self.assertEqual(self.request(origin, body=json.dumps(body).encode(), path='/api/home/travel')[0], 200)
            travel.assert_called_once_with('a'*64, 8, 'b'*64)

    def test_gravity_save_action_rejects_cross_origin(self):
        with mock.patch.object(self.web.controller, 'save_gravity_home', return_value={'ok': True}) as save:
            body = b'{"name":"test","replace":false,"started_at":100}'
            self.assertEqual(self.request('https://attacker.example', body=body,
                                          path='/api/home/gravity-save')[0], 403)
            save.assert_not_called()
            self.assertEqual(self.request('http://127.0.0.1:8765', body=body,
                                          path='/api/home/gravity-save')[0], 200)
            save.assert_called_once_with('test', False, started_at=100)

    def test_http_passes_session_identity_to_actions(self):
        for action, method, body, args, kwargs in [
            ('follow', 'follow', dict(enabled=False, stamp=123), (False,), dict(started_at=10, stamp=123)),
            ('shutdown', 'shutdown', {}, (), dict(started_at=10)),
            ('screen-jog', 'screen_jog', dict(direction=1, stamp=12, begin=False), (1,10,12), dict(begin=False)),
            ('screen-jog', 'screen_jog', dict(direction=5, stamp=13, begin=True), (5,10,13), dict(begin=True)),
            ('screen-jog', 'screen_jog', dict(direction=-5, stamp=14, begin=False), (-5,10,14), dict(begin=False))]:
            with mock.patch.object(self.web.controller, method, return_value={'ok': True}) as call:
                result = self.request('http://127.0.0.1:8765', path='/api/robot/' + action,
                                      body=json.dumps({**body, 'started_at':10}).encode())
                self.assertEqual(result[0], 200)
                call.assert_called_once_with(*args, **kwargs)

    def test_stale_csv_or_invalid_feedback_does_not_appear_live(self):
        from telemetry import read_latest_state, state_from_row
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / 'logs').mkdir()
            path = project / 'logs/servo_test.csv'
            controller = mock.Mock()
            controller.status.return_value = dict(running=True, started_at=None)
            path.write_text('host_time,fb_valid\n1,0\n', encoding='utf-8')
            self.assertFalse(read_latest_state(project, controller)['online'])
            path.write_text('fb_valid,error\n0,'+'中'*12000+'\n0,正常\n', encoding='utf-8')
            self.assertEqual(read_latest_state(project, controller)['error'], '正常')
            row = dict(fb_valid='1', fb_age_ms='-1', fb_rate_hz='10',
                       **{f'q_act_{i}':'0' for i in range(1,7)})
            self.assertEqual(state_from_row(project, row, .1)['source'], 'unavailable')

    def test_gravity_never_falls_back_to_old_csv_feedback(self):
        with mock.patch.object(self.web.controller, 'live_telemetry', return_value=None), \
                mock.patch.object(self.web.controller, 'status', return_value={'process_mode': 'gravity'}), \
                mock.patch.object(self.web, 'read_latest_state') as fallback:
            self.assertFalse(self.web.latest_state()['online'])
            fallback.assert_not_called()

    def test_camera_endpoint_returns_only_current_frame(self):
        handler = object.__new__(self.web.Handler)
        handler.path = '/api/camera.jpg'
        handler.wfile = io.BytesIO()
        handler.send_response = mock.Mock()
        handler.send_header = mock.Mock()
        handler.end_headers = mock.Mock()
        with mock.patch.object(self.web.controller, 'camera_frame', return_value=(b'jpeg', 123, 59.7)):
            handler.do_GET()
        handler.send_response.assert_called_with(200)
        handler.send_header.assert_any_call('X-Frame-Id', '123')
        handler.send_header.assert_any_call('X-Capture-Fps', '59.7')
        self.assertEqual(handler.wfile.getvalue(), b'jpeg')
        handler.send_response.reset_mock()
        with mock.patch.object(self.web.controller, 'camera_frame', return_value=None):
            handler.do_GET()
        handler.send_response.assert_called_with(204)

    def test_controller_status_exposes_startup_error(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'controller.log'
            path.write_text('其他日志\n错误: HOME 等待超时；实际误差(度): [0, 0, -3.08]\nTraceback\n', encoding='utf-8')
            with mock.patch.object(self.web.controller, 'status', return_value={'running': False, 'exit_code': 1}), \
                 mock.patch.object(self.web.controller, 'log_path', path):
                status = self.web.controller_status()
            self.assertEqual(status['error_summary'], 'HOME 等待超时；实际误差(度): [0, 0, -3.08]')


if __name__ == '__main__': unittest.main()
