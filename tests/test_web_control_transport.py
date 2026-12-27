"""Real IPC with an isolated Python worker. No camera, motor library or HTTP server."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'web'))
sys.path.insert(1, str(ROOT))
from robot_process import RobotProcess
from robot_follow.runtime.screen_jog import ScreenJog
from robot_follow.runtime.telemetry import LiveTelemetryPublisher
from robot_follow.runtime.windows_control import WindowsCommands


def fake_worker():
    """Respond to the same control channel and return measured-state placeholders."""
    stopped = threading.Event()
    following = threading.Event()
    ready = Path(os.environ['REBOT_WEB_READY_PATH'])
    gravity = 'REBOT_GRAVITY_MODE' in os.environ
    set_follow = lambda enabled: following.set() if enabled else following.clear()
    channel = WindowsCommands(stopped.set, None if gravity else set_follow, logs=ready.parent)
    publisher = LiveTelemetryPublisher.from_environment().start()
    try:
        jog = ScreenJog(receive=channel.receive)
        ready.write_text(str(os.getpid()), encoding='ascii')
        while not stopped.wait(.01):
            now = time.monotonic()
            moving = following.is_set()
            publisher.offer(dict(host_time=now, fb_valid=1, fb_age_ms=5, following=int(moving),
                                 jog=jog.read(now, moving), phase='gravity' if gravity else ''))
        print('模拟任务已正常退出', flush=True)
    finally:
        publisher.close()
        channel.close()


class WorkerTransportTests(unittest.TestCase):
    def wait_for_row(self, robot, **expected):
        end = time.monotonic() + 5
        while robot.process.poll() is None and time.monotonic() < end:
            sample = robot.live_telemetry()
            if sample and all(sample[0].get(key) == value for key, value in expected.items()):
                return
            time.sleep(.005)
        self.fail(f'Waiting for {expected}, worker log: {robot.log_path.read_text(encoding="utf-8")}')

    @mock.patch.dict(os.environ, REBOT_PYTHON=sys.executable)
    @mock.patch('robot_process.WINDOWS', True)
    def test_real_child_receives_keys_pause_and_shutdown(self):
        # Only replace the child entry point. Keep platform launch options,
        # environment, private command channel and UDP feedback intact.
        original = subprocess.Popen

        def spawn(args, **options):
            self.assertNotIn('pass_fds', options)
            self.assertEqual(options['stdin'], subprocess.DEVNULL)
            return original([args[0], '-u', str(Path(__file__).resolve()), '--fake-worker'], **options)

        for gravity in (False, True):
            with self.subTest(gravity=gravity), tempfile.TemporaryDirectory() as directory:
                robot = RobotProcess(directory)
                with mock.patch.object(robot, '_other_controller', return_value=False), \
                        mock.patch('robot_process.subprocess.Popen', side_effect=spawn):
                    start = robot.start_gravity if gravity else robot.start
                    start(screen_follow=True)
                try:
                    self.wait_for_row(robot, following='0', phase='gravity' if gravity else '')
                    self.assertTrue(robot.status()['ready'])
                    session = robot.started_at
                    if not gravity:
                        robot.follow(True, started_at=session, stamp=int(time.time()*1000))
                        self.wait_for_row(robot, following='1')
                        robot.screen_jog(1, session, int(time.time()*1000))
                        self.wait_for_row(robot, jog='1')
                        robot.follow(False, started_at=session)
                        self.wait_for_row(robot, following='0', jog='0')
                    robot.shutdown(started_at=session)
                    self.assertEqual(robot.process.wait(timeout=5), 0)
                    self.assertIn('模拟任务已正常退出', robot.log_path.read_text(encoding='utf-8'))
                finally:
                    if robot.process.poll() is None:
                        # This process runs only fake_worker() in this test file.
                        robot.process.kill()
                        robot.process.wait()
                    robot.status()
                self.assertIsNone(robot.windows_control)
                self.assertIsNone(robot.lock_file)
                self.assertIsNone(robot.telemetry)


if __name__ == '__main__':
    if sys.argv[1:] == ['--fake-worker']:
        fake_worker()
    else:
        unittest.main()
