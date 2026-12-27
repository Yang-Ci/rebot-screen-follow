import hashlib
import json
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'web'))
from home_manager import HomeManager
from robot_process import RobotProcess
from robot_follow.configuration.home_snapshot import read_home_snapshot
from robot_follow.runtime.home_profiles import save_profile


class HomeManagerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.manager = HomeManager(self.root)
        self.path = save_profile(self.manager.directory, '用户甲', [0] * 6, [.1, .2, .3])

    def test_list_and_check_revalidate_before_use(self):
        item = self.manager.list()[0]
        self.assertEqual(item['name'], '用户甲')
        with mock.patch.object(self.manager, 'validate', return_value={'valid': True}) as validator:
            self.assertEqual(self.manager.checked_path(item['id']), self.path)
            validator.assert_called_once_with('用户甲', [0.] * 6, save=False)

    def test_tampered_or_external_paths_rejected(self):
        for profile_id in ('../other', 'a'*63, '', None):
            with self.subTest(profile_id=profile_id), self.assertRaises(ValueError):
                self.manager.read(profile_id)
        data = json.loads(self.path.read_text())
        data['name'] = '其他用户'
        self.path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            self.manager.read(self.path.stem)
        self.assertEqual(self.manager.list(), [])

    def test_same_name_overwrite_invalidates_preview_travel_and_start(self):
        before = self.manager.list()[0]
        revision = before['revision']
        self.assertEqual(read_home_snapshot(self.path, revision)[0]['home_joint_pos'], [0.]*6)
        updated = save_profile(self.manager.directory, '用户甲', [.1]*6, [.1, .2, .3])
        self.assertEqual(updated, self.path)
        self.assertNotEqual(self.manager.list()[0]['revision'], revision)
        robot = RobotProcess(self.root)
        with mock.patch('home_manager.subprocess.run') as run, mock.patch.object(robot, '_launch') as launch:
            with self.assertRaisesRegex(ValueError, 'HOME 已更新'):
                self.manager.travel(before['id'], 8, revision)
            with self.assertRaisesRegex(ValueError, 'HOME 已更新'):
                robot.start(home_profile=before['id'], screen_follow=True, home_revision=revision)
            with self.assertRaisesRegex(ValueError, 'HOME 已更新'):
                read_home_snapshot(self.path, revision)
            run.assert_not_called()
            launch.assert_not_called()

    def test_revision_follows_selected_or_default_pose_into_worker(self):
        robot = RobotProcess(self.root)
        revision = self.manager.list()[0]['revision']
        default = self.root / 'config/home_pose.json'
        default.write_bytes(self.path.read_bytes())
        with mock.patch.object(robot.homes, 'validate'), mock.patch.object(robot, '_launch') as launch:
            for name, path in ((self.path.stem, self.path), ('', default)):
                robot.start(home_profile=name, screen_follow=True, home_revision=revision)
                args = launch.call_args.args[1]
                self.assertEqual(args[args.index('--home-file')+1], str(path))
                self.assertEqual(args[args.index('--home-revision')+1], revision)
        default.write_text('{}')
        with self.assertRaisesRegex(ValueError, 'HOME 已更新'):
            robot.start(home_profile='', screen_follow=True, home_revision=revision)

    def test_failed_validation_is_reported(self):
        result = subprocess.CompletedProcess([], 1, '', 'HOME_ERROR=HOME 超出工作空间\n')
        with mock.patch('home_manager.subprocess.run', return_value=result):
            with self.assertRaisesRegex(ValueError, '超出工作空间'):
                self.manager.validate('用户甲', [0]*6, save=True)

    def test_save_is_blocked_while_controller_running(self):
        robot = RobotProcess(self.root)
        with mock.patch.object(robot, '_running', return_value=True), \
                mock.patch.object(robot.homes, 'validate') as validate:
            with self.assertRaisesRegex(RuntimeError, '退出'):
                robot.save_home('用户甲', [0]*6)
            validate.assert_not_called()

    def test_gravity_save_refuses_stale_or_unstable_feedback(self):
        robot = RobotProcess(self.root)
        robot.process_mode = 'gravity'
        row = {'phase': 'gravity', 'home_ready': '1', 'fb_valid': '1', 'fb_age_ms': '10',
               **{f'q_act_{i}': '0' for i in range(1, 7)}}
        robot.telemetry = mock.Mock()
        with mock.patch.object(robot, '_ready', return_value=True), \
                mock.patch.object(robot.homes, 'validate') as validate:
            for sample in ((row, .4), ({**row, 'home_ready': '0'}, .01)):
                robot.telemetry.latest.return_value = sample
                with self.assertRaisesRegex(RuntimeError, '新鲜的实际反馈'):
                    robot.save_gravity_home('测试')
            validate.assert_not_called()

    def test_save_rechecks_measurement_time_and_rejects_stale_or_changed_pose(self):
        robot = RobotProcess(self.root)
        robot.process_mode = 'gravity'
        robot.process = mock.Mock()
        robot.telemetry = mock.Mock()
        row = dict(phase='gravity', gravity_state='LOCKED', home_ready='1', fb_valid='1',
                   host_time=str(time.monotonic()), fb_age_ms='10',
                   **{f'q_act_{i}': '0' for i in range(1, 7)})
        with mock.patch.object(robot, '_ready', return_value=True), \
                mock.patch.object(robot.homes, 'validate'):
            # Repeatedly republishing an old measurement with a new packet time
            # is not a fresh reading, even when it is still below the age cap.
            robot.telemetry.latest.return_value = row, .01
            with self.assertRaisesRegex(RuntimeError, '校验后'):
                robot.save_gravity_home('测试')
            for changes, message in [({'q_act_5': '.1'}, '姿态已变化'),
                                     ({'home_ready': '0'}, '尚未锁定'),
                                     ({'fb_valid': '0'}, '反馈无效')]:
                def feedback():
                    if robot.telemetry.latest.call_count == 1:
                        return row, .01
                    return {**row, **changes, 'fb_age_ms':'0', 'host_time':str(time.monotonic())}, 0.
                robot.telemetry.latest.reset_mock()
                robot.telemetry.latest.side_effect = feedback
                with self.assertRaisesRegex(RuntimeError, message):
                    robot.save_gravity_home('测试')
        robot.process.send_signal.assert_not_called()
        self.assertIsNone(robot.home_save)

    def test_validation_does_not_block_manual_shutdown_or_target_another_session(self):
        robot = RobotProcess(self.root)
        robot.process_mode = 'gravity'
        first = robot.process = mock.Mock()
        first.poll.return_value = None
        second = mock.Mock()
        def validate(*args, **kwargs):
            self.assertFalse(robot.lock.locked())
            with self.assertRaisesRegex(RuntimeError, '重复保存'):
                robot.save_gravity_home('第二个请求')
            robot.shutdown()
            robot.process, robot.stopping = second, False
        with mock.patch.object(robot, '_stable_gravity_pose', return_value=[0.]*6), \
                mock.patch.object(robot.homes, 'validate', side_effect=validate):
            with self.assertRaisesRegex(RuntimeError, '已退出或切换'):
                robot.save_gravity_home('测试')
        first.send_signal.assert_called_once()
        second.send_signal.assert_not_called()
        self.assertIsNone(robot.home_save)

    def test_gravity_save_does_not_claim_success_when_return_was_aborted(self):
        robot = RobotProcess(self.root)
        robot.log_path = self.root / 'return.log'
        robot.log_path.write_text('[Return-to-zero error / 回零错误] CAN timeout')
        process = mock.Mock(returncode=0)
        process.poll.return_value = 0
        with mock.patch.object(robot.homes, 'validate') as validate:
            robot._finish_gravity_home(process, '测试', [0.]*6)
            self.assertEqual(robot.home_save['state'], 'failed')
            self.assertIn('未确认回零', robot.home_save['error'])
            validate.assert_not_called()

    def test_gravity_save_marks_failed_if_handoff_fails(self):
        robot = RobotProcess(self.root)
        robot.ready_path = self.root / 'ready'
        robot.ready_path.write_text('stop_failed=12345')
        process = mock.Mock(pid=12345)
        process.poll.return_value = None
        process.wait.side_effect = subprocess.TimeoutExpired('fake', .2)
        with mock.patch.object(robot.homes, 'validate') as validate:
            robot._finish_gravity_home(process, '测试', [0.]*6)
            self.assertEqual(robot.home_save['state'], 'failed')
            self.assertIn('交接失败', robot.home_save['error'])
            validate.assert_not_called()

    def test_gravity_is_exclusive_and_shutdown_can_be_retried(self):
        import signal
        robot = RobotProcess(self.root)
        python = self.root / '.venv-arm/bin/python'
        python.parent.mkdir(parents=True)
        python.touch()
        class Process:
            pid = 12345
            returncode = None
            signals = []
            def poll(self): return self.returncode
            def send_signal(self, signum): self.signals.append(signum)
        with mock.patch.object(robot, '_other_controller', return_value=False), \
                mock.patch('robot_process.subprocess.Popen', return_value=Process()) as popen:
            robot.start_gravity()
            self.assertEqual(robot.status()['process_mode'], 'gravity')
            self.assertIn('pass_fds', popen.call_args.kwargs)
            with self.assertRaises(RuntimeError): robot.start()
            with self.assertRaises(RuntimeError): robot.follow(True)
            with self.assertRaises(RuntimeError): robot.save_home('甲', [0]*6)
            robot.shutdown()
            self.assertEqual(robot.process.signals, [signal.SIGINT])
            robot.ready_path.write_text('stop_failed=12345')
            self.assertFalse(robot.status()['stopping'])
            robot.shutdown()
            self.assertEqual(robot.process.signals, [signal.SIGINT, signal.SIGINT])
            robot.process.returncode = 0
            robot.status()

    def test_start_passes_only_validated_profile_path(self):
        robot = RobotProcess(self.root)
        python = self.root / '.venv-arm/bin/python'
        python.parent.mkdir(parents=True)
        python.touch()
        class Process:
            pid = 12345
            returncode = None
            def poll(self): return self.returncode
        with mock.patch.object(robot, '_other_controller', return_value=False), \
                mock.patch.object(robot.homes, 'validate', return_value={'valid': True}) as validator, \
                mock.patch('robot_process.subprocess.Popen', return_value=Process()) as popen:
            robot.start(home_profile=self.path.stem)
            args = popen.call_args.args[0]
            self.assertEqual(args[args.index('--home-file')+1], str(self.path))
            validator.assert_called_once()
            robot.process.returncode = 0
            robot.status()


if __name__ == '__main__':
    unittest.main()
