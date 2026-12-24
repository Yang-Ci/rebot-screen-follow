import queue
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.control.compliant_follow import (
    CompliantFollow, CompliantPause, HARDWARE_KD, NATIVE_VEL_TAU_S, PalmSpring,
    TASK_LIMIT, TASK_LIMITS)
from robot_follow.control.components import ServoComponents
from robot_follow.control.servo import ServoContext, ServoSettings, run_servo_loop
from robot_follow.configuration.follow import FollowConfiguration
from robot_follow.configuration.validation import validate_follow_cfg
from robot_follow.runtime.control import RunControl
from robot_follow.runtime.observation import TargetObservation
from test_gravity_session import FakeRobot


class CompliantTests(unittest.TestCase):
    def setUp(self):
        self.settings = SimpleNamespace(workspace_min=np.array([-.4, -.2, .1]),
            workspace_max=np.array([.4, .4, .6]), workspace_radius=.42, max_accel=.3,
            target_stale_s=.12, max_vel_joint=2., position_deadband=.01)
        self.p = np.array([.1, .1, .35])
        self.R = np.eye(3)

    def test_same_palm_after_wrist_translation_and_rotation_keeps_goal(self):
        spring = PalmSpring(self.p, self.R)
        extrinsic = np.eye(4)
        extrinsic[:3, 3] = [.05, -.02, .01]
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        extrinsic[:3, :3] = rotation
        palm = np.array([.17, .10, .71])
        for seq, (pos, rot) in enumerate(((self.p, self.R), (self.p + .03, rotation))):
            obs = rotation.T @ (rot.T @ (palm - pos) - extrinsic[:3, 3])
            spring.observe(obs, pos, rot, extrinsic, .35, seq, .01)
            np.testing.assert_allclose(spring.goal, palm - extrinsic[:3, 3] - [0., 0., .35])
            # A repeat of a camera frame must not be reprojected at another pose.
            spring.observe(obs, pos + .1, rot, extrinsic, .35, seq, .01)
            np.testing.assert_allclose(spring.goal, palm - extrinsic[:3, 3] - [0., 0., .35])

    def test_large_target_change_needs_three_distinct_observations(self):
        spring = PalmSpring(self.p, self.R)
        for seq in (1, 1, 2):
            spring.observe(np.array([.1, 0., .35]), self.p, self.R, np.eye(4), .35, seq, .01)
            np.testing.assert_array_equal(spring.goal, self.p)
        spring.observe(np.array([.1, 0., .35]), self.p, self.R, np.eye(4), .35, 3, .01)
        np.testing.assert_allclose(spring.goal, self.p + [.1, 0., 0.])

    def test_reference_cannot_drive_through_workspace_wall_or_table(self):
        p = self.p.copy()
        p[0] = self.settings.workspace_max[0]
        spring = PalmSpring(p, self.R)
        spring.goal = p + [.1, 0., 0.]
        wall = spring.advance(p, .02, True, .04, .1, self.settings, self.R)
        self.assertTrue(wall)
        np.testing.assert_allclose(spring.reference, p)
        with self.assertRaisesRegex(CompliantPause, '桌面'):
            spring.advance(np.array([.1, .1, .22]), .02, True, .04, .1, self.settings, self.R)

    def test_reference_slew_loss_and_restoring_torque(self):
        spring = PalmSpring(self.p, self.R)
        spring.goal = self.p + [.2, 0., 0.]
        for tracking in [True] * 35 + [False] * 35:
            v = spring.velocity.copy()
            spring.advance(self.p, .02, tracking, .04, .1, self.settings, 2.*self.R)
            self.assertLessEqual(np.linalg.norm(spring.velocity), .040000001)
            self.assertLessEqual(np.linalg.norm(v - spring.velocity), .002000001)
        np.testing.assert_allclose(spring.velocity, 0.)
        hold = spring.reference.copy()
        force = spring.torque(hold + [.05, 0., 0.], self.R, np.eye(6), np.zeros(6))
        np.testing.assert_allclose(force, [-TASK_LIMITS[0], 0., 0., 0., 0., 0.])
        np.testing.assert_allclose(spring.torque(hold, self.R, np.eye(6), np.zeros(6)), 0.)

    def test_spring_saturation_preserves_damping_braking(self):
        spring = PalmSpring(self.p, self.R)
        # Deflected +0.10m on X (spring saturates at -TASK_LIMITS[0] = -2.0),
        # rebounding rapidly back toward reference with vx = -0.10 m/s.
        rebound = spring.torque(self.p + [.10, 0., 0.], self.R, np.eye(6),
                                np.array([-.10, 0., 0., 0., 0., 0.]))
        # Damping must oppose the rebound (less negative than -TASK_LIMITS[0]).
        self.assertGreater(rebound[0], -TASK_LIMITS[0] + .5)
        self.assertLess(rebound[0], 0.)

    def test_deadband_hysteresis_suppresses_stationary_noise_pingpong(self):
        spring = PalmSpring(self.p, self.R)
        # With deadband=0.024 and hysteresis=1.5, stationary exit threshold is 0.036m.
        for seq, dz in enumerate((.025, -.025, .030, -.030), 1):
            spring.observe(np.array([0., 0., .35 + dz]), self.p, self.R, np.eye(4), .35, seq, .024, 1.5)
            np.testing.assert_array_equal(spring.goal, self.p)
        # A real move beyond 0.036m exits deadband and tracks accurately.
        spring.observe(np.array([.045, 0., .35]), self.p, self.R, np.eye(4), .35, 5, .024, 1.5)
        np.testing.assert_allclose(spring.goal, self.p + [.045, 0., 0.])
        # While moving (out of deadband), finer updates (> 0.5 * deadband = 0.012m) track smoothly.
        spring.observe(np.array([.060, 0., .35]), self.p, self.R, np.eye(4), .35, 6, .024, 1.5)
        np.testing.assert_allclose(spring.goal, self.p + [.060, 0., 0.])

    def test_cached_feedback_drives_existing_sender_and_hands_back(self):
        robot = FakeRobot()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 15.
        ctx = SimpleNamespace(robot=robot, t_tcp_camera=np.eye(4), desired_depth=.35,
            max_vel_cart=.1, lambda_gain_xyz=np.ones(3)*2,
            compute_tcp_fk_and_jacobian=lambda robot, q: (self.p + q[:3], self.R, np.eye(6)))
        original = robot.arm._send_mit_positions
        session = CompliantFollow(ctx)
        now = [1.]
        robot.read_recent_joint_positions = lambda: (robot.q.copy(), now[0])
        session.sender.clock = lambda: now[0]
        def tick(point, seq):
            sample = {'source':'cache', 'time':now[0], 'actual':robot.q.copy()}
            return session.tick(sample, self.settings, point, seq, now[0] - .01, 1.)[1]
        with patch('robot_follow.control.compliant_follow.time.monotonic', side_effect=lambda: now[0]), \
             patch('robot_follow.control.compliant_follow.time.sleep', side_effect=lambda dt: now.__setitem__(0, now[0]+dt)):
            for seq in range(65):
                now[0] += .02
                row = tick(np.array([.12, 0., .35]), seq)
                robot.arm._send_mit_positions([0.]*7)
            self.assertGreater(row['ref_x_m'], self.p[0])
            self.assertGreater(row['task_peak_nm'], 0.)
            self.assertLessEqual(row['task_peak_nm'], TASK_LIMIT)
            for index, motor in enumerate(robot.arm.motors[:6]):
                kp_sent, kd_sent = motor.send_mit.call_args.args[2:4]
                self.assertEqual(kp_sent, 0.)
                self.assertAlmostEqual(kd_sent, float(HARDWARE_KD[index]))
            robot.arm.set_joint_angle.assert_called_with(7, 15.)
            for seq in range(30):
                now[0] += .02
                row = tick(None, seq+65)
            np.testing.assert_allclose(session.spring.velocity, 0.)
            last_stamp, last_q = session.history[-1]
            changes_deg = np.array([.01, -.02, .03, -.04, .05, -.06])
            for interval in (-.00025, 0., .125):
                now[0] = max(last_stamp, last_stamp + interval)
                sample = dict(source='cache', time=last_stamp + interval,
                              actual=last_q + np.deg2rad(changes_deg))
                with self.subTest(interval=interval), self.assertRaisesRegex(RuntimeError, '柔顺反馈间隔异常') as exc:
                    session.tick(sample, self.settings, None, 200, now[0], 0.)
                message = str(exc.exception)
                self.assertIn(f'prev_s={last_stamp:.9f} now_s={sample["time"]:.9f}', message)
                self.assertIn(f'dt_ms={interval * 1000:+.6f}', message)
                for i, change in enumerate(changes_deg, 1):
                    self.assertIn(f'J{i}={change:+.6f}', message)
            with self.assertRaisesRegex(RuntimeError, '缓存'):
                session.tick({'source':'direct', 'actual':robot.q, 'time':now[0]},
                             self.settings, None, 200, now[0], 0.)
            session.close()
            self.assertIs(robot.arm._send_mit_positions, original)
            self.assertIsNone(session.spring)
            # Resume at a new measured pose, without jumping to the old target.
            robot.q[1] += .03
            now[0] += .02
            row = tick(None, 201)
            self.assertEqual(row['tracking_error_m'], 0.)
            session.close()

    def test_305_reordered_feedback_keeps_packet_until_next_valid_sample(self):
        robot = FakeRobot()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        ctx = SimpleNamespace(robot=robot, t_tcp_camera=np.eye(4), desired_depth=.35,
            max_vel_cart=.1, lambda_gain_xyz=np.ones(3),
            compute_tcp_fk_and_jacobian=lambda robot, q: (self.p, self.R, np.eye(6)))
        session = CompliantFollow(ctx)
        previous = 1154.045857177
        reordered = 1154.045845209

        def tick(stamp, j1_deg, now):
            q = np.zeros(6)
            q[0] = np.deg2rad(j1_deg)
            # GravitySender captures its clock before the module clock is patched.
            with patch('robot_follow.control.compliant_follow.time.monotonic', return_value=now), \
                    patch.object(session.sender, 'clock', return_value=now):
                return session.tick(dict(source='cache', actual=q, time=stamp), self.settings,
                                    None, 0, now, 1.)[1]

        tick(previous, 0., previous)
        packet = session.sender.snapshot
        for stamp in (reordered, previous, reordered):
            row = tick(stamp, .021973, previous + .005)
            self.assertIn('乱序', row['error'])
            self.assertIs(session.sender.snapshot, packet)
            self.assertEqual(len(session.history), 1)
            np.testing.assert_array_equal(session.qd, np.zeros(6))
        with self.assertRaisesRegex(RuntimeError, '缓存'):
            tick(reordered, .021973, previous + .041)
        with self.assertRaisesRegex(RuntimeError, '间隔异常'):
            tick(previous - .002, 0., previous)
        with self.assertRaisesRegex(RuntimeError, '反馈跳变'):
            tick(previous + .010, 1.9, previous + .011)
        row = tick(previous + .010, .04, previous + .011)
        self.assertNotIn('error', row)
        self.assertEqual(len(session.history), 2)
        self.assertAlmostEqual(session.qd[0], -np.expm1(-.010 / .04) * np.deg2rad(.04) / .010)
        self.assertEqual(session.sender.snapshot[0], previous + .010)

    def test_servo_entry_uses_palm_commands_and_releases_sender_on_pause(self):
        robot = FakeRobot()
        robot.hold = Mock()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        robot.read_recent_joint_positions = lambda: (robot.q.copy(), time.monotonic())
        original = robot.arm._send_mit_positions
        cfg = FollowConfiguration()
        parts = ServoComponents.from_configuration(cfg)
        observation = TargetObservation()
        control, commands = RunControl(), queue.SimpleQueue()
        stop, rows, lock = threading.Event(), [], threading.Lock()
        sample = lambda: dict(actual=robot.q.copy(), command=robot.q.copy(), time=time.monotonic(),
                              source='cache', read_ms=.1, rate_hz=100.)
        ctx = ServoContext(stop_ctrl=stop, web_control=False, web_commands=commands, lock=lock,
            control=control, follow_enabled=True, robot=robot, servo_state=parts.state,
            observation=observation, near_limit_home=False, feedback_sampler=SimpleNamespace(snapshot=sample),
            home_joint_pos=robot.q, control_status={}, axis_q_gate=parts.axis_noise, kf=parts.target_filter,
            fast_start=parts.fast_start, slow_follow=parts.slow_follow, desired_depth=.35,
            lead_gate=parts.lead, t_tcp_camera=np.eye(4), lambda_gain_xyz=np.ones(3)*2,
            desired_rotation=self.R, max_vel_cart=.1, static_vel_hold=parts.static_hold,
            stationary_joint_hold=False, stationary_joint_hold_active=[False],
            diag_recorder=SimpleNamespace(log=rows.append), live_publisher=None, feedback_hz=100.,
            compute_tcp_fk_and_jacobian=lambda r,q: (self.p, self.R, np.eye(6)),
            pause_outside_workspace=None, apply_stationary_joint_hold=None,
            table_safety_enabled=True, compliant_follow=True)
        worker = threading.Thread(target=run_servo_loop, args=(ctx, ServoSettings.from_configuration(cfg)))
        commands.put(True)
        worker.start()
        try:
            deadline = time.monotonic() + 2.
            while not any(r.get('task_peak_nm', 0.) > .01 for r in rows) and time.monotonic() < deadline:
                with lock:
                    observation.position_cam = [.10, 0., .35]
                    observation.visible = True
                    observation.sequence += 1
                    observation.observed_at = time.monotonic() - .02
                time.sleep(.02)
            self.assertTrue(any(r.get('task_peak_nm', 0.) > .01 for r in rows), ctx.control_status)
            commands.put(False)
            deadline = time.monotonic() + 1.
            while not any(r['motion_mode'] == 'paused' for r in rows) and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue(any(r['motion_mode'] == 'paused' for r in rows))
            self.assertIs(robot.arm._send_mit_positions, original)
            self.assertFalse(control.servo_failed)
        finally:
            stop.set()
            worker.join(2.)
            self.assertFalse(worker.is_alive())

    def test_native_velocity_and_positive_micro_jitter_guard(self):
        robot = FakeRobot()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        ctx = SimpleNamespace(robot=robot, t_tcp_camera=np.eye(4), desired_depth=.35,
            max_vel_cart=.1, lambda_gain_xyz=np.ones(3),
            compute_tcp_fk_and_jacobian=lambda robot, q: (self.p, self.R, np.eye(6)))
        session = CompliantFollow(ctx)
        t0 = 10.0
        with patch('robot_follow.control.compliant_follow.time.monotonic', return_value=t0):
            session.tick(dict(source='cache', actual=np.zeros(6), time=t0), self.settings, None, 0, t0, 1.)
        # Tiny positive micro-jitter (0.1ms) with 0.02 deg move must not spike finite-difference qd.
        q_jitter = np.zeros(6)
        q_jitter[0] = np.deg2rad(.02)
        with patch('robot_follow.control.compliant_follow.time.monotonic', return_value=t0 + .0002):
            session.tick(dict(source='cache', actual=q_jitter, time=t0 + .0001), self.settings, None, 0, t0, 1.)
        np.testing.assert_array_equal(session.qd, np.zeros(6))
        # When native firmware velocity is supplied, use fast filtering instead of finite difference.
        native_vel = np.array([.25, -.10, 0., 0., 0., 0.])
        with patch('robot_follow.control.compliant_follow.time.monotonic', return_value=t0 + .011):
            session.tick(dict(source='cache', actual=q_jitter, velocity=native_vel, time=t0 + .0101),
                         self.settings, None, 0, t0, 1.)
        expected = -np.expm1(-.010 / NATIVE_VEL_TAU_S) * native_vel
        np.testing.assert_allclose(session.qd, expected, atol=1e-6)

    def test_fast_observation_ahead_of_cache_stamp_keeps_tracking(self):
        robot = FakeRobot()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        ctx = SimpleNamespace(robot=robot, t_tcp_camera=np.eye(4), desired_depth=.35,
            max_vel_cart=.1, lambda_gain_xyz=np.ones(3) * 2,
            compute_tcp_fk_and_jacobian=lambda robot, q: (self.p, self.R, np.eye(6)))
        session = CompliantFollow(ctx)
        now = [2.0]
        session.sender.clock = lambda: now[0]
        with patch('robot_follow.control.compliant_follow.time.monotonic', side_effect=lambda: now[0]):
            # Complete 0.6s startup ramp with an active observation.
            for seq in range(1, 36):
                now[0] += .02
                session.tick(dict(source='cache', actual=robot.q.copy(), time=now[0] - .01),
                             self.settings, np.array([.08, 0., .35]), seq, now[0] - .015, 1.)
            # New camera frame arrives 8ms ahead of the oldest-axis cache stamp.
            now[0] += .01
            fast_obs_time = now[0] - .002
            cache_stamp = now[0] - .010
            _, row = session.tick(dict(source='cache', actual=robot.q.copy(), time=cache_stamp),
                                  self.settings, np.array([.09, 0., .35]), 36, fast_obs_time, 1.)
            self.assertEqual(row['reference_tracking'], 1)
            self.assertEqual(session.spring.last_sequence, 35)
            # Next tick cache stamp advances past fast_obs_time and interpolates cleanly.
            now[0] += .01
            _, row = session.tick(dict(source='cache', actual=robot.q.copy(), time=now[0] - .001),
                                  self.settings, np.array([.09, 0., .35]), 36, fast_obs_time, 1.)
            self.assertEqual(row['reference_tracking'], 1)
            self.assertEqual(session.spring.last_sequence, 36)

    def test_soft_boundary_pause_recovers_without_locking_servo_failed(self):
        robot = FakeRobot()
        robot.hold = Mock()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        robot.read_recent_joint_positions = lambda: (robot.q.copy(), time.monotonic())
        original = robot.arm._send_mit_positions
        cfg = FollowConfiguration()
        parts = ServoComponents.from_configuration(cfg)
        observation = TargetObservation()
        control, commands = RunControl(), queue.SimpleQueue()
        stop, rows, lock = threading.Event(), [], threading.Lock()
        tcp = [self.p.copy()]
        sample = lambda: dict(actual=robot.q.copy(), command=robot.q.copy(), time=time.monotonic(),
                              source='cache', read_ms=.1, rate_hz=100.)
        ctx = ServoContext(stop_ctrl=stop, web_control=False, web_commands=commands, lock=lock,
            control=control, follow_enabled=True, robot=robot, servo_state=parts.state,
            observation=observation, near_limit_home=False, feedback_sampler=SimpleNamespace(snapshot=sample),
            home_joint_pos=robot.q, control_status={}, axis_q_gate=parts.axis_noise, kf=parts.target_filter,
            fast_start=parts.fast_start, slow_follow=parts.slow_follow, desired_depth=.35,
            lead_gate=parts.lead, t_tcp_camera=np.eye(4), lambda_gain_xyz=np.ones(3)*2,
            desired_rotation=self.R, max_vel_cart=.1, static_vel_hold=parts.static_hold,
            stationary_joint_hold=False, stationary_joint_hold_active=[False],
            diag_recorder=SimpleNamespace(log=rows.append), live_publisher=None, feedback_hz=100.,
            compute_tcp_fk_and_jacobian=lambda r, q: (tcp[0].copy(), self.R, np.eye(6)),
            pause_outside_workspace=None, apply_stationary_joint_hold=None,
            table_safety_enabled=True, compliant_follow=True)
        worker = threading.Thread(target=run_servo_loop, args=(ctx, ServoSettings.from_configuration(cfg)))
        commands.put(True)
        worker.start()
        try:
            deadline = time.monotonic() + 1.5
            while not any(r['motion_mode'] == 'compliant' for r in rows) and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue(any(r['motion_mode'] == 'compliant' for r in rows))
            # Simulate human pushing the arm outside workspace: should pause cleanly, NOT set servo_failed.
            tcp[0] = np.array([.60, .10, .35])
            deadline = time.monotonic() + 1.5
            while control.following and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertFalse(control.following)
            self.assertFalse(control.servo_failed)
            self.assertIs(robot.arm._send_mit_positions, original)
            self.assertIn('已暂停', ctx.control_status.get('error', ''))
            # Move back into workspace and press R: should resume compliant follow.
            tcp[0] = self.p.copy()
            before = len(rows)
            commands.put(True)
            deadline = time.monotonic() + 1.5
            while not any(r['motion_mode'] == 'compliant' for r in rows[before:]) and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue(any(r['motion_mode'] == 'compliant' for r in rows[before:]))
            self.assertFalse(control.servo_failed)
        finally:
            stop.set()
            worker.join(2.)
            self.assertFalse(worker.is_alive())

    def test_frozen_depth_observation_moves_goal_only_laterally(self):
        spring = PalmSpring(self.p, self.R)
        spring.observe(np.array([0., 0., .40]), self.p, self.R, np.eye(4), .35, 1, .01)
        np.testing.assert_allclose(spring.goal, self.p + [0., 0., .05])
        # Held depth reports z == desired, which must not pull the range back.
        spring.observe(np.array([.02, -.01, .35]), self.p, self.R, np.eye(4), .35, 2, .01,
                       quality='frozen')
        np.testing.assert_allclose(spring.goal, self.p + [.02, -.01, .05])
        # A degraded frame that jumps far is treated as interference.
        before = spring.goal.copy()
        self.assertFalse(spring.observe(np.array([.20, 0., .35]), self.p, self.R, np.eye(4), .35, 3,
                                        .01, quality='bridged'))
        np.testing.assert_array_equal(spring.goal, before)

    def test_goal_median_rejects_single_frame_spike(self):
        spring = PalmSpring(self.p, self.R, goal_median=True)
        xs = [.020, .022, .024, .055, .026, .028]
        for seq, x in enumerate(xs, 1):
            spring.observe(np.array([x, 0., .35]), self.p, self.R, np.eye(4), .35, seq, .01, 1.)
            self.assertLess(spring.goal[0] - self.p[0], .03, f'spike leaked at seq {seq}')

    def test_velocity_smoothing_softens_onset_without_slowing_stop(self):
        sharp, soft = PalmSpring(self.p, self.R), PalmSpring(self.p, self.R)
        for spring in (sharp, soft):
            spring.goal = self.p + [.2, 0., 0.]
        sharp.advance(self.p, .02, True, .04, 2., self.settings, 2. * self.R)
        soft.advance(self.p, .02, True, .04, 2., self.settings, 2. * self.R, smooth_tau=.06)
        self.assertLess(np.linalg.norm(soft.velocity), np.linalg.norm(sharp.velocity))
        for _ in range(60):
            soft.advance(self.p, .02, True, .04, 2., self.settings, 2. * self.R, smooth_tau=.06)
        self.assertAlmostEqual(np.linalg.norm(soft.velocity), .04, places=4)
        for _ in range(20):
            soft.advance(self.p, .02, False, .04, 2., self.settings, 2. * self.R, smooth_tau=.06)
        np.testing.assert_allclose(soft.velocity, 0.)

    def _session(self, **overrides):
        robot = FakeRobot()
        robot.arm.set_joint_angle = Mock()
        robot.get_command_pos = lambda: robot.q.copy()
        robot.get_gripper_deg = lambda: 0.
        ctx = SimpleNamespace(robot=robot, t_tcp_camera=np.eye(4), desired_depth=.35,
            max_vel_cart=.1, lambda_gain_xyz=np.ones(3) * 2,
            compute_tcp_fk_and_jacobian=lambda robot, q: (self.p, self.R, np.eye(6)))
        settings = SimpleNamespace(**vars(self.settings), **overrides)
        return robot, CompliantFollow(ctx, settings), settings

    def test_short_dropout_keeps_following_and_long_loss_holds(self):
        robot, session, settings = self._session(compliant_loss_grace_s=.35)
        now = [3.0]
        session.sender.clock = lambda: now[0]

        def tick(point, seq, obs_time):
            sample = dict(source='cache', actual=robot.q.copy(), time=now[0] - .005)
            return session.tick(sample, settings, point, seq, obs_time, 1.)[1]

        with patch('robot_follow.control.compliant_follow.time.monotonic', side_effect=lambda: now[0]):
            seq = 0
            for seq in range(1, 41):   # finish 0.6 s handoff and start moving
                now[0] += .02
                tick(np.array([.15, 0., .35]), seq, now[0] - .015)
            goal = session.spring.goal.copy()
            moving = np.linalg.norm(session.spring.velocity)
            self.assertGreater(moving, .01)
            # 0.2 s dropout: goal kept, still moving toward it.
            last_obs = now[0] - .015
            for _ in range(10):
                now[0] += .02
                row = tick(None, seq, last_obs)
            self.assertEqual(row['coasting'], 1)
            np.testing.assert_array_equal(session.spring.goal, goal)
            self.assertGreater(np.linalg.norm(session.spring.velocity), 0.)
            # Palm comes back: tracking resumes with the same goal, no restart.
            seq += 1
            now[0] += .02
            row = tick(np.array([.15, 0., .35]), seq, now[0] - .015)
            self.assertEqual(row['reference_tracking'], 1)
            self.assertEqual(row['coasting'], 0)
            # A real loss: after the grace window the spring settles to a hold.
            last_obs = now[0] - .015
            for _ in range(60):
                now[0] += .02
                row = tick(None, seq, last_obs)
            self.assertEqual(row['coasting'], 0)
            np.testing.assert_allclose(session.spring.velocity, 0.)
            np.testing.assert_allclose(session.spring.goal, session.spring.reference)

    def test_compliant_configuration_validation(self):
        cfg = FollowConfiguration().load_follow_cfg('config/follow.yaml')
        validate_follow_cfg(cfg)
        for key, value in (('compliant_loss_grace_s', 1.5), ('compliant_smooth_tau_s', -.1),
                           ('compliant_degraded_max_step', .2)):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                validate_follow_cfg(dict(cfg, follow=dict(cfg['follow'], **{key: value})))
        bad = dict(cfg, follow=dict(cfg['follow'], compliant_task_limits=[10., 1., 1., 1., 1., 1.]))
        with self.assertRaisesRegex(ValueError, 'compliant_task_limits'):
            validate_follow_cfg(bad)
        bad_kd = dict(cfg, follow=dict(cfg['follow'], compliant_hardware_kd=[-0.1, 0., 0., 0., 0., 0.]))
        with self.assertRaisesRegex(ValueError, 'compliant_hardware_kd'):
            validate_follow_cfg(bad_kd)
