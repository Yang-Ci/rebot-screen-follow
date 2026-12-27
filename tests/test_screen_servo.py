"""Screen worker feedback, image roll and freshness contracts."""
import math
from pathlib import Path
from queue import SimpleQueue
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.runtime.control import RunControl, apply_servo_commands
from robot_follow.control.feedback import verify_home_joint_position
from robot_follow.control.screen_servo import camera_roll_rad, ScreenFeedback, _y_clearance
from web.telemetry import state_from_row


class ScreenFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.sample = dict(actual=np.zeros(6), command=np.zeros(6), source='cache',
                           time=100., read_ms=1.)
        self.feedback = ScreenFeedback()
        self.sampler = Mock(last_error='')
        self.sampler.snapshot.return_value = self.sample
        self.sampler.take_motor_fault.return_value = ''
        self.fk = Mock(return_value=(np.zeros(3), np.eye(3), np.eye(6)))
        self.ctx = SimpleNamespace(feedback_sampler=self.sampler, robot=Mock(),
                                   compute_tcp_fk_and_jacobian=self.fk)

    def read(self, elapsed, *, following=True):
        with patch('robot_follow.control.screen_servo.time.monotonic', return_value=100.+elapsed):
            return self.feedback.read(self.ctx, following)

    def test_measured_roll_and_vertical_degeneracy(self):
        for angle in (0., math.pi/2, -math.pi/2):
            s, c = math.sin(angle), math.cos(angle)
            transform = np.eye(4)
            transform[:3,:3] = [[c, s, 0], [0, 0, 1], [s, -c, 0]]
            self.assertAlmostEqual(camera_roll_rad(np.eye(3), transform), angle)
        self.assertIsNone(camera_roll_rad(np.eye(3), np.eye(4)))

    def test_cache_age_uses_oldest_stamp_and_distinct_fk(self):
        first, error = self.read(.010)
        self.assertFalse(error)
        self.assertNotIn('tcp_pose', self.sample)
        self.assertIs(self.read(.035)[0]['tcp_pose'], first['tcp_pose'])
        self.fk.assert_called_once()
        self.assertEqual(self.read(.045), (None, ''))
        self.assertIn('过期', self.read(.101)[1])
        self.sample['time'] += .12
        self.assertIsNotNone(self.read(.121)[0])
        self.assertEqual(self.fk.call_count, 2)

    def test_motor_fault_never_uses_gap_grace(self):
        self.read(.01)
        self.sampler.snapshot.return_value = None
        self.sampler.take_motor_fault.return_value = 'J4 驱动故障'
        self.assertIn('J4', self.read(.02)[1])

    def test_pause_does_not_reuse_grace_on_restart(self):
        self.read(.01)
        self.read(.02, following=False)
        self.sampler.snapshot.return_value = None
        self.assertIn('缺失', self.read(.03)[1])

    def test_shutdown_stops_while_vision_is_blocked_and_rejects_queued_enable(self):
        control = RunControl(following=True)
        commands = SimpleQueue()
        context = SimpleNamespace(control=control, robot=SimpleNamespace(is_stopping=lambda: False),
                                  web_commands=commands, lock=Lock(), follow_enabled=True)
        commands.put('shutdown')
        commands.put(True)
        self.assertTrue(apply_servo_commands(context))  # continue to issue the hold
        self.assertTrue(control.quit_requested.is_set())
        self.assertFalse(control.following)

    def test_y_display_compares_command_and_feedback_and_expires(self):
        self.fk.return_value = (np.array([.14, -.097, .3]), np.eye(3), None)
        sample = dict(actual=np.zeros(6), tcp_pose=(np.array([.14, -.096, .3]), None, None))
        settings = SimpleNamespace(workspace_min=[-.4, -.1, .03])
        clearance = _y_clearance(self.ctx, settings, np.full(6, .01), sample)
        self.assertAlmostEqual(clearance['y_remaining_mm'], 3.)
        row = {f'q_{key}_{i}': '0' for i in range(1, 7) for key in ('act', 'cmd')}
        row.update(clearance, fb_valid='1', q_cmd_valid='1', fb_age_ms='5', fb_rate_hz='100',
                   y_per_100mm='-43.8')
        state = state_from_row(Path('unused'), row, .03)
        self.assertEqual(state['y_actual_mm'], -96.)
        self.assertEqual(state['y_command_mm'], -97.)
        self.assertEqual(state['y_per_100mm'], -43.8)
        self.assertNotIn('y_actual_mm', state_from_row(Path('unused'), row, 2.))

    def test_home_verification_rejects_bad_target(self):
        with self.assertRaises(RuntimeError):
            verify_home_joint_position(np.zeros(6), np.full(6, np.nan))
