"""Exercise real loopback sockets and file exclusion without any hardware."""
from pathlib import Path
from queue import Queue
import secrets
import tempfile
from threading import Event
import time
import unittest

from robot_follow.runtime.screen_jog import ScreenJog
from robot_follow.runtime.windows_control import WindowsCommands, WindowsControl


class ControlChannelTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.logs = Path(temp.name)
        self.parent = WindowsControl(self.logs, secrets.token_hex(12))
        self.addCleanup(self.parent.close)
        self.stop = Event()
        self.requests = Queue()

    def connect(self, env=None, *, gravity=False):
        child = WindowsCommands(self.stop.set, None if gravity else self.requests.put,
                                env=self.parent.env if env is None else env, logs=self.logs)
        self.addCleanup(child.close)
        return child

    def test_ordered_follow_keys_pause_and_shutdown(self):
        child = self.connect()
        self.parent.follow(True)
        self.assertTrue(self.requests.get(timeout=2))
        now = time.monotonic()
        self.parent.key(now + .15, 1)
        self.parent.key(now + .18, 4)
        self.parent.follow(True)  # barrier on the same TCP stream
        self.assertTrue(self.requests.get(timeout=2))
        jog = ScreenJog(receive=child.receive)
        self.assertEqual(jog.read(now, True), 1)
        self.assertEqual(jog.read(now + .16, True), 1)
        self.parent.key(now + .20, -1)
        self.parent.follow(False)
        self.assertFalse(self.requests.get(timeout=2))
        self.assertEqual(jog.read(now, True), 0)
        self.parent.shutdown()
        self.assertTrue(self.stop.wait(2))

    def test_parent_disappears_and_child_retains_lock(self):
        self.connect()
        self.parent.close()
        self.assertTrue(self.stop.wait(2))
        self.assertFalse(self.requests.get(timeout=2))
        with self.assertRaisesRegex(RuntimeError, '已有控制'):
            self.connect()

    def test_vertical_renewals_never_initiate_motion_or_switch_axes(self):
        child = self.connect()
        jog = ScreenJog(receive=child.receive)
        now = time.monotonic()

        def read(at, code):
            self.parent.key(now + at + .19, code)
            self.parent.follow(True)  # Process the key before the read.
            self.assertTrue(self.requests.get(timeout=2))
            return jog.read(now + at, True)

        self.assertEqual(read(0., 6), 0)
        self.assertEqual(read(.01, 5), 5)
        self.assertEqual(read(.12, 6), 5)
        self.assertEqual(read(.22, 4), 0)
        self.assertEqual(read(.23, -5), -5)
        self.assertEqual(read(.24, -6), -5)
        self.assertEqual(read(.25, 0), 0)
        self.assertEqual(read(.26, -6), 0)
        self.assertEqual(read(.30, -5), -5)
        self.assertEqual(read(.51, -6), 0)

    def test_wrong_token_cannot_attach_or_block_next_connection(self):
        env = dict(self.parent.env, REBOT_WINDOWS_CONTROL_TOKEN='x'*24)
        with self.assertRaises((EOFError, OSError)):
            self.connect(env)
        self.connect(gravity=True)
        self.parent.shutdown()
        self.assertTrue(self.stop.wait(2))

    def test_shutdown_during_import_prevents_activation(self):
        self.parent.shutdown()
        with self.assertRaises(InterruptedError):
            self.connect()

    def test_gravity_worker_cannot_follow(self):
        self.connect(gravity=True)
        self.parent.follow(True)
        self.assertTrue(self.stop.wait(2))
        self.assertTrue(self.requests.empty())

    def test_missing_session(self):
        with self.assertRaisesRegex(RuntimeError, '控制会话'):
            self.connect({})
