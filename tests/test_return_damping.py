"""Offline checks for the bounded J4 trim. No SDK connection."""
from contextlib import nullcontext
from math import radians
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import numpy as np

from robot_follow.control.gravity_sender import GravitySender
from robot_follow.control.return_damping import J4ReturnDamper


class ReturnDampingTests(unittest.TestCase):
    def test_approach_lag_noise_and_negative_support_are_untouched(self):
        for support, target, angles in (
                (1.67, 0., [.6, .4, .2, .15, .04, .02, .04, .02]),
                (1.67, 0., [-.4, -.3, -.2, -.1, -.01, .02]),
                (1.67, .2, [0., .1, .2, .3, .4, .5]),
                (1.67, .12, [.02, .06, .1, .14]),
                (-1., 0., [0., .1, .2, .3, .4])):
            with self.subTest(angles=angles, support=support):
                damper = J4ReturnDamper()
                for i, angle in enumerate(angles):
                    self.assertEqual(damper.apply(support, radians(target), radians(angle), i*.005),
                                     support)

    def test_limits_and_release(self):
        for support, limit in ((1.67, .08), (.5, .025)):
            damper = J4ReturnDamper()
            angles = np.radians([0.] + [.65]*50 + [0.]*50)
            applied = np.array([damper.apply(support, 0., a, i*.005) for i, a in enumerate(angles)])
            self.assertAlmostEqual(damper.peak, limit)
            self.assertAlmostEqual(min(applied), support - limit)
            self.assertLessEqual(max(abs(np.diff(applied))), .003 + 1e-12)
            self.assertEqual(applied[-1], support)

    def test_repeated_feedback_and_gaps_do_not_create_velocity(self):
        damper = J4ReturnDamper()
        damper.apply(1., 0., 0., 1.)
        for stamp in (1., .995, 1.080, 1.085):
            self.assertEqual(damper.apply(1., 0., .01, stamp), 1.)

    def test_screen_packets_only_change_j4_torque_at_end_then_fade_on_stale_feedback(self):
        now = [2.]
        motors = [NS(send_mit=Mock()) for _ in range(6)]
        arm = NS(motors=motors, motor_count=6, _send_mit_positions=Mock(),
                 config=NS(motors=[NS(kp=50., kd=5.) for _ in motors]),
                 _io_lock_guard=lambda timeout: nullcontext())
        actual = np.zeros(6)
        model = NS(effortLimit=[14.]*6, getJointId=int, joints=[NS(idx_v=i) for i in range(6)])
        robot = NS(model=model, joint_names=range(6), six_axis=True,
                   gravity_torque=lambda q: np.array([0., 1., 2., 1.67, .1, .2]),
                   read_recent_joint_positions=lambda: (actual.copy(), now[0]))
        sender = GravitySender(arm, clock=lambda: now[0])
        sender.prepare_supported_return(np.zeros(6), actual.copy(), now[0], robot)

        def send(angle, remaining):
            now[0] += .005
            actual[3] = radians(angle)
            sender.send_return([0.]*6, weight=1., remaining_s=remaining, lock_timeout=.1)
            return np.array([motor.send_mit.call_args.args for motor in motors])

        base = send(0., .75)
        np.testing.assert_array_equal(send(.3, .60), base)
        # Last measured J4 reversal, sampled at the sender's 5 ms period.
        for i, angle in enumerate(np.linspace(-.04, .29, 66)):
            packet = send(angle, .325 - .005*i)
            np.testing.assert_array_equal(packet[:, :4], base[:, :4])
            np.testing.assert_array_equal(np.delete(packet[:, 4], 3), np.delete(base[:, 4], 3))
        self.assertLess(packet[3, 4], 1.67)
        self.assertGreaterEqual(packet[3, 4], 1.59)
        self.assertIn('末段最大减力', sender.return_summary())
        robot.read_recent_joint_positions = lambda: (actual, now[0] - .049)
        np.testing.assert_array_equal(send(.3, 0.), packet)
        self.assertIn('过期', sender.return_warning)
        now[0] += .5
        np.testing.assert_array_equal(send(.3, 0.)[:, 4], np.zeros(6))
