"""Numerical IK, pose reuse and directional limits for face-only turns."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np

from robot_follow.control.kinematics import (
    compute_damped_pseudoinverse, compute_manipulability, solve_joint_velocity)
from robot_follow.control.screen_follow import ScreenFollow


class DampedSolveTests(unittest.TestCase):
    def test_adaptive_velocity_matches_svd_even_at_rank_loss(self):
        settings = NS(damping_base=.01, damping_adaptive=True,
                      manipulability_threshold=.05, min_manipulability_speed_scale=.2)
        twist = np.arange(6, dtype=float)
        for sigma in (1., .03, 1e-12, 0.):
            j = np.eye(6)
            j[0, 5], j[5, 5] = .5, sigma
            self.assertAlmostEqual(compute_manipulability(j), sigma, places=14)
            damping = .01 * (1 + 100*max(0., .05-sigma))
            scale = max(.2, min(1., sigma/.05))
            u, s, vt = np.linalg.svd(j)
            expected = (vt.T * (s/(s*s + damping*damping))) @ u.T
            np.testing.assert_allclose(compute_damped_pseudoinverse(j, damping), expected, atol=1e-11)
            np.testing.assert_allclose(solve_joint_velocity(j, twist, settings),
                                       expected @ twist * scale, atol=1e-11)
            np.testing.assert_array_equal(twist, np.arange(6))


class FaceTurnTests(unittest.TestCase):
    def setUp(self):
        self.screen = ScreenFollow(8)
        self.command, self.measured = np.zeros((2, 6))
        self.robot = Mock(q_min=np.full(6, -2.), q_max=np.full(6, 2.))
        self.robot.get_command_pos.return_value = self.command
        self.tcp = np.array([0., 0., .4])
        self.j = np.eye(6)
        self.pose = (self.tcp, np.eye(3), self.j)
        self.fk = Mock(return_value=self.pose)
        self.ctx = NS(robot=self.robot, t_tcp_camera=np.eye(4), home_joint_pos=np.zeros(6),
                      compute_tcp_fk_and_jacobian=self.fk, max_vel_cart=.1)
        self.settings = NS(max_vel_angular=1., max_vel_joint=1., max_accel=.3,
                           workspace_min=np.full(3, -1.), workspace_max=np.ones(3),
                           workspace_radius=1., damping_base=.01, damping_adaptive=False)
        self.feedback = {'actual': self.measured, 'tcp_pose': self.pose}
        self.stamp = 1.

    def track(self, x=.3, jog=0):
        for _ in range(35):
            self.stamp += .02
            self.screen.tick(self.ctx, self.settings, (x, 0., 1.), self.stamp, .02,
                             self.feedback, jog=jog)

    def test_feedback_or_command_near_limit_stops_outward_and_permits_retreat(self):
        for q in (self.command, self.measured):
            self.screen.reset()
            self.robot.reset_mock()
            q[4] = self.robot.q_max[4] - .004
            self.track()
            self.assertEqual(self.screen.limit_reason, 'J5关节限位')
            self.robot.joint_vel_cmd.assert_not_called()
            self.track(-.3)
            self.assertLess(self.robot.joint_vel_cmd.call_args.args[0][4], 0.)
            self.assertEqual(self.screen.limit_reason, '')
            q.fill(0.)

    def test_residual_translation_cannot_cross_measured_workspace_wall_or_table(self):
        # Even a purely angular twist yields a small translation after damping.
        self.settings.damping_base = .1
        self.settings.workspace_max[0] = .4
        for axis, near, sign, reason in [(0, .399, .5, 'X上限'), (2, .231, -.5, '桌面高度')]:
            self.screen.reset()
            self.j[:] = np.eye(6)
            self.j[axis, 4] = sign
            measured_tcp = self.tcp.copy()
            measured_tcp[axis] = near
            self.feedback['tcp_pose'] = measured_tcp, np.eye(3), self.j
            self.track()
            self.assertEqual(self.screen.limit_reason, reason)
            self.robot.joint_vel_cmd.assert_not_called()

    def test_limit_pure_roll_only_if_neither_tcp_nor_pointing_can_change(self):
        self.measured[5] = self.robot.q_max[5] - .004
        for sign in (-1., 1.):
            self.screen.reset()
            self.robot.reset_mock()
            self.fk.reset_mock()
            self.j[5, 4], self.j[5, 5] = -.5*sign, sign
            self.track()
            self.assertEqual(self.fk.call_count, self.robot.joint_vel_cmd.call_count)
            dq = self.robot.joint_vel_cmd.call_args.args[0]
            self.assertGreater(dq[4], 0.)
            self.assertEqual(dq[5], 0.)
            self.track(-.3)
            self.assertLess(self.robot.joint_vel_cmd.call_args.args[0][5], 0.)

        for axis in (0, 3):
            self.screen.reset()
            self.robot.reset_mock()
            self.j[axis, 5] = .01
            self.track()
            self.assertEqual(self.screen.limit_reason, 'J6关节限位')
            self.robot.joint_vel_cmd.assert_not_called()
            self.j[axis, 5] = 0.

    def test_jog_with_face_still_stops_entire_motion_at_j6_limit(self):
        self.command[5] = self.robot.q_max[5] - .004
        self.j[5, 4] = -.5
        self.track(jog=1)
        self.assertEqual(self.screen.translation.limit_reason, 'J6关节限位')
        self.assertEqual(self.screen.translation.mode, 'jog_limit')
        self.assertEqual(self.screen.translation.speed, 0.)
        self.robot.reset_mock()
        self.track(jog=1)
        self.robot.joint_vel_cmd.assert_not_called()


if __name__ == '__main__':
    unittest.main()
