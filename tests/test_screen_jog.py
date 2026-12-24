import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np

from robot_follow.control.screen_follow import ScreenFollow


class ScreenJogTests(unittest.TestCase):
    def setUp(self):
        self.screen = ScreenFollow(8)
        self.robot = Mock(q_min=np.full(6, -2.), q_max=np.full(6, 2.))
        self.q = np.zeros(6)
        self.robot.get_command_pos.side_effect = lambda: self.q.copy()
        self.ctx = NS(robot=self.robot, t_tcp_camera=np.eye(4), home_joint_pos=np.zeros(6),
                      max_vel_cart=.12,
                      compute_tcp_fk_and_jacobian=lambda robot, q: (
                          np.array([0., 0., .4])+q[:3], np.eye(3), np.eye(6)))
        self.settings = NS(target_stale_s=.12, max_vel_angular=1., max_vel_joint=1.,
                           workspace_min=np.full(3, -1.), workspace_max=np.ones(3),
                           workspace_radius=1., damping_base=.01, damping_adaptive=False,
                           max_accel=1.)

    def tick(self, direction, point=None, hold=False):
        self.stamp = getattr(self, 'stamp', 0.) + .01
        return self.screen.tick(self.ctx, self.settings, point, self.stamp, .01,
                                {'actual': self.q}, jog=direction, face_enabled=point is not None,
                                immediate_hold=hold)

    def move(self, direction, point=None):
        for _ in range(40):
            self.tick(direction, point)

    def test_keys_work_without_face_and_release_holds(self):
        self.move(0)
        self.robot.joint_vel_cmd.assert_not_called()
        for direction in (1, -1):
            self.move(direction)
            dq = self.robot.joint_vel_cmd.call_args.args[0]
            self.assertGreater(direction*dq[2], .039)
            self.assertLessEqual(abs(dq[2]), .04)
            np.testing.assert_allclose(dq[[0, 1, 3, 4, 5]], 0.)
            self.robot.reset_mock()
            self.assertEqual(self.tick(0), 0.)
            self.assertEqual(self.screen.translation.speed, 0.)
            self.robot.hold.assert_called_once()
            self.robot.joint_vel_cmd.assert_not_called()

    def test_keys_preserve_confirmed_turn_and_release_stops_only_translation(self):
        face = (.33, 0., .9)
        self.move(0, face)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[4], 0.)
        np.testing.assert_allclose(dq[:3], 0.)
        started = self.screen.started
        self.move(1, face)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[2], 0.)
        self.assertGreater(dq[4], 0.)
        self.tick(0, face)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[4], 0.)
        np.testing.assert_allclose(dq[:3], 0.)
        self.assertEqual(self.screen.started, started)

    def test_home_axis_survives_face_turn_loss_release_and_reverse(self):
        def fk(robot, q):
            c, s = np.cos(q[4]), np.sin(q[4])
            return np.array([0., 0., .4]), np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), np.eye(6)
        self.ctx.compute_tcp_fk_and_jacobian = fk
        self.ctx.home_joint_pos[4] = np.pi / 2
        self.move(1)
        self.move(1, (.33, 0., .9))
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[0], .039)
        self.assertGreater(dq[4], 0.)
        self.q[4] = .35
        self.tick(1)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[0], .039)
        np.testing.assert_allclose(dq[1:], 0., atol=1e-10)
        self.tick(0)
        self.q[4] = -.6
        self.move(-1)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertLess(dq[0], -.039)
        np.testing.assert_allclose(dq[1:], 0., atol=1e-10)

    def test_invalid_home_axis_never_uses_current_direction(self):
        self.ctx.t_tcp_camera[:3, 2] = 0.
        with self.assertRaisesRegex(RuntimeError, 'HOME'):
            self.move(1)
        self.robot.joint_vel_cmd.assert_not_called()

    def test_limit_latches_both_motion_components_until_key_release(self):
        face = (.33, 0., .9)
        self.move(1, face)
        self.assertIsNotNone(self.screen.started)
        self.settings.workspace_max[2] = .405
        self.robot.reset_mock()
        self.move(1, face)
        self.assertEqual(self.screen.translation.limit_reason, 'Z上限')
        self.assertIsNone(self.screen.started)
        self.robot.joint_vel_cmd.assert_not_called()
        self.tick(0, face)
        self.move(-1, face)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertLess(dq[2], 0.)
        self.assertGreater(dq[4], 0.)

    def test_pause_cancels_jog_even_if_key_held(self):
        self.move(1)
        self.robot.reset_mock()
        self.assertEqual(self.tick(1, hold=True), 0.)
        self.robot.hold.assert_called_once()
        self.robot.joint_vel_cmd.assert_not_called()
        self.assertFalse(self.screen.jog)

    def test_orientation_lock_corrects_drift_with_coupled_joints(self):
        # A translation along the optical axis needs both J2 and J3 here.
        def fk(robot, q):
            a = q[1]+q[2]
            c, s = np.cos(a), np.sin(a)
            rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
            j = np.eye(6)
            j[1], j[4] = j[4].copy(), j[1].copy()
            j[4, 2] = 1.
            return np.array([0., 0., .4+q[2]]), rotation, j

        self.ctx.compute_tcp_fk_and_jacobian = fk
        self.move(1)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertGreater(dq[2], 0.)
        self.assertAlmostEqual(dq[1], -dq[2], places=4)
        self.q[1] = .002
        self.tick(1)
        dq = self.robot.joint_vel_cmd.call_args.args[0]
        self.assertLess(dq[1]+dq[2], 0.)

    def test_no_velocity_outward_at_joint_limit(self):
        self.robot.q_min[2] = -.005
        self.move(-1)
        self.robot.joint_vel_cmd.assert_not_called()
        self.assertEqual(self.screen.translation.mode, 'jog_limit')
        self.assertIn('J3', self.screen.translation.limit_reason)

    def test_y_boundary_does_not_restart_outward_pulses_or_block_retreat(self):
        self.ctx.t_tcp_camera[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
        self.settings.workspace_min[1] = -.10
        self.q[1] = -.09
        self.move(1)
        self.assertLess(self.robot.joint_vel_cmd.call_args.args[0][1], 0.)
        self.robot.reset_mock()
        self.q[1] = -.095
        for i in range(151, 311):
            if i == 175:
                self.screen.reset()
            self.assertEqual(self.tick(1), 0.)
        self.robot.joint_vel_cmd.assert_not_called()
        self.assertEqual(self.screen.translation.limit_reason, 'Y下限')
        self.assertEqual(self.tick(-1), 0.)
        self.assertGreater(self.tick(-1), 0.)
        self.assertGreater(self.robot.joint_vel_cmd.call_args.args[0][1], 0.)
        self.assertEqual(self.screen.translation.limit_reason, '')
