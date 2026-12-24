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

    def test_roll_rejects_incomplete_turns_without_clipping(self):
        self.robot.q_min[5], self.robot.q_max[5] = np.deg2rad([-80., 80.])
        for start in (0., -9.9, 9.9):
            self.q[5] = np.deg2rad(start)
            self.move(2, (.4, .1, .9))
            self.assertEqual(self.screen.roll.mode, 'roll_limit')
            self.assertIn('无法完整旋转', self.screen.roll.message)
            self.tick(0)
        self.robot.set_screen_j6.assert_not_called()
        self.robot.joint_vel_cmd.assert_not_called()

    def test_roll_in_both_directions_is_quintic_and_exclusive(self):
        self.robot.q_min[5], self.robot.q_max[5] = np.deg2rad([-80., 80.])
        self.robot.set_screen_j6.side_effect = lambda angle: self.q.__setitem__(5, angle)
        self.q[5] = np.deg2rad(-25.)
        for start, end in ((-25., 65.), (65., -25.)):
            positions = []
            for _ in range(1180):
                self.tick(2, (.4, .2, .9))
                positions.append(np.degrees(self.q[5]))
            u = np.minimum(1., np.arange(len(positions))*.01/11.25)
            expected = start + (end-start)*u**3*(10.-15.*u+6.*u**2)
            np.testing.assert_allclose(positions, expected, atol=1e-9)
            self.assertLessEqual(max(abs(np.diff(positions))), .15)
            self.assertEqual(self.screen.roll.mode, 'roll_done')
            self.robot.joint_vel_cmd.assert_not_called()
            self.tick(0)

    def test_second_press_restores_original_command_after_tracking_and_pause(self):
        self.robot.q_min[5], self.robot.q_max[5] = np.deg2rad([-90., 90.])
        self.robot.set_screen_j6.side_effect = lambda angle: self.q.__setitem__(5, angle)
        self.q[5] = np.deg2rad(-1.486)
        original = self.q[5]
        for _ in range(1150):
            self.tick(2)
        self.assertEqual(self.screen.roll.mode, 'roll_done')
        self.assertIn('再按 1 返回', self.screen.roll.message)
        self.tick(0)
        self.q[5] = np.deg2rad(79.)  # Following moved J6 after rotation.
        self.tick(0, hold=True)
        self.move(2)
        self.assertEqual(self.screen.roll.target, original)
        self.assertIn('返回', self.screen.roll.message)
        self.tick(0)  # Interrupt the return and retry.
        for _ in range(1150):
            self.tick(2)
        self.assertEqual(self.screen.roll.mode, 'roll_done')
        self.assertEqual(self.q[5], original)
        self.assertIsNone(self.screen.roll.origin)
        self.tick(0)
        self.q[5] = np.deg2rad(5.)
        self.tick(2)
        self.assertAlmostEqual(np.degrees(self.screen.roll.target), -85.)

    def test_interrupted_turn_at_zero_restores_zero_and_rechecks_limits(self):
        self.robot.set_screen_j6.side_effect = lambda angle: self.q.__setitem__(5, angle)
        for _ in range(500):
            self.tick(2)
        self.tick(0, hold=True)
        self.assertGreater(self.q[5], 0.)
        self.assertEqual(self.screen.roll.origin, 0.)
        self.assertIsNone(ScreenFollow(8).roll.origin)
        self.robot.q_min[5] = .01
        self.robot.set_screen_j6.reset_mock()
        self.tick(2)
        self.assertEqual(self.screen.roll.mode, 'roll_limit')
        self.robot.set_screen_j6.assert_not_called()
        self.tick(0)
        self.robot.q_min[5] = -2.
        for _ in range(700):
            self.tick(2)
        self.assertEqual(self.screen.roll.mode, 'roll_done')
        self.assertEqual(self.q[5], 0.)

    def test_roll_checks_actual_and_cancels_on_hold(self):
        self.robot.q_min[5], self.robot.q_max[5] = np.deg2rad([-80., 80.])
        self.q[5] = np.deg2rad(11.)
        measured = self.q.copy()
        measured[5] = np.deg2rad(9.)
        self.screen.tick(self.ctx, self.settings, None, 1., .01, {'actual': measured}, jog=2)
        self.assertEqual(self.screen.roll.mode, 'roll_limit')
        self.robot.set_screen_j6.assert_not_called()
        self.tick(0)
        self.move(2)
        self.robot.set_screen_j6.assert_called()
        self.tick(0, hold=True)
        count = self.robot.set_screen_j6.call_count
        self.move(0)
        self.assertEqual(count, self.robot.set_screen_j6.call_count)
        self.assertEqual(self.screen.roll.mode, '')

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
