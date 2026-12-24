"""Exercise HOME trajectories and return handoffs with fake motors."""
import importlib
import math
import sys
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.runtime.resources import RuntimeResources


class HomeMotionTests(unittest.TestCase):
    def setUp(self):
        with patch.dict(sys.modules, {'motorbridge': SimpleNamespace(Controller=Mock, Mode=Mock)}):
            self.module = importlib.import_module('vendor.rebot_control.rebot.controller')
        self.arm = self.module.ReBotRSMITController()
        self.arm.motors = [Mock() for _ in range(7)]
        self.arm.motors[-1].send_mit.side_effect = lambda *args: self.arm.worker_stop_event.set()

    def tick(self):
        self.arm.worker_stop_event.clear()
        self.arm._control_loop()
        return np.array([motor.send_mit.call_args.args[:2] for motor in self.arm.motors])

    def test_return_velocity_tracks_quintic_without_changing_positions(self):
        cfg = self.arm.config.return_zero
        build = self.module.ReturnPlan.build
        for angle in (-4.15, 0., 4.15, 70., -70.):
            with self.subTest(angle=angle):
                start = np.deg2rad([0., 62.7, 0., angle, 0., 0.])
                plan = build(start, cfg, 200., thermal=False, handoff=start)
                off = build(start, replace(cfg, j4_velocity_gain=0.), 200.,
                            thermal=False, handoff=start)
                self.assertEqual(list(plan.samples()), list(off.samples()))
                self.assertEqual(off.j4_peak_rad_s, 0.)
                peak = np.clip(-angle * .4 * 1.875 * 200 / plan.arm_steps, -3., 3.)
                u = np.linspace(0., 1., plan.arm_steps + 1)
                expected = peak * 16. * u**2 * (1. - u)**2
                actual = [plan.j4_velocity(plan.handoff_steps + i) for i in range(len(u))]
                np.testing.assert_allclose(np.rad2deg(actual), expected, atol=1e-12)
                self.assertEqual(plan.j4_velocity(plan.handoff_steps - 1), 0.)
                self.assertEqual(plan.j4_velocity(plan.handoff_steps + len(u)), 0.)

    def test_return_velocity_requires_six_axes_and_support_and_valid_settings(self):
        cfg = self.arm.config.return_zero
        start = [.1] * 6
        build = self.module.ReturnPlan.build
        self.assertEqual(build(start, cfg, 200., thermal=False).j4_peak_rad_s, 0.)
        self.assertEqual(build(start + [0.], cfg, 200., thermal=True,
                               handoff=start).j4_peak_rad_s, 0.)
        for key, limit in [('j4_velocity_gain', 1.), ('j4_velocity_cap_deg_s', 3.)]:
            disabled = replace(cfg, **{key: 0.})
            self.assertEqual(build(start, disabled, 200., thermal=True,
                                   handoff=start).j4_peak_rad_s, 0.)
            for invalid in (-.01, limit + .01, math.inf, math.nan):
                with self.assertRaises(ValueError):
                    replace(cfg, **{key: invalid})

    def test_home_approach_completes_one_quintic_for_all_axes_within_speed_limit(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            module = importlib.import_module('rebot_adapter')
        robot = object.__new__(module.RebotAdapter)
        robot.io = SimpleNamespace(arm=self.arm, gripper_deg=6.)
        robot.q_min, robot.q_max = np.full(6, -3.), np.full(6, 3.)
        robot.get_current_pos = robot.get_command_pos
        start = np.array([-.09, -.12, -.21, -.24, 1.43, .44])
        goal = np.array([-37.15, 35.31, 48.21, -24.78, 8.30, -.59])
        self.arm.command_positions[:] = np.deg2rad([*start, 6.])
        self.arm.control_hz = 20.
        packets = []
        def now():
            return len(packets) / self.arm.control_hz
        def advance(seconds):
            for _ in range(round(seconds * self.arm.control_hz)):
                packets.append(np.rad2deg(self.tick()[:, 0]))
        with patch.object(module, 'time', SimpleNamespace(time=now, sleep=advance, monotonic=now)), \
                patch.object(self.module, 'time', SimpleNamespace(perf_counter=now, sleep=lambda _: None)):
            robot.move_to_joints(np.deg2rad(goal), speed_deg_s=4., synchronized_home=True,
                                 raise_on_timeout=True, timeout=15.)
        steps = math.ceil(2.0 * max(abs(goal - start)) / 4. * self.arm.control_hz)
        self.assertGreaterEqual(len(packets), steps)
        samples = np.array(packets)
        s = np.minimum(np.arange(1, len(samples) + 1) / steps, 1.)
        expected = start + np.outer(10*s**3 - 15*s**4 + 6*s**5, goal-start)
        np.testing.assert_allclose(samples[:, :6], expected, atol=1e-9)
        speed = np.diff(np.vstack([start, samples[:, :6]]), axis=0) * self.arm.control_hz
        self.assertLessEqual(np.max(abs(speed)), 4.)
        np.testing.assert_allclose(samples[:, 6], 6.)

    def test_home_waits_for_cached_actual_arrival_without_synchronous_reads(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            module = importlib.import_module('rebot_adapter')
        robot = object.__new__(module.RebotAdapter)
        robot.io = SimpleNamespace(arm=self.arm, gripper_deg=0.)
        robot.q_min, robot.q_max = np.full(6, -3.), np.full(6, 3.)
        robot.get_current_pos = Mock(side_effect=AssertionError('unexpected synchronous read'))
        goal = robot.get_command_pos()
        read_actual = Mock(side_effect=[goal + .10, goal.copy()])
        robot.move_to_joints(goal, synchronized_home=True, read_actual_joints=read_actual,
                             raise_on_timeout=True)
        self.assertEqual(read_actual.call_count, 2)
        robot.get_current_pos.assert_not_called()

    def test_hold_replaces_home_trajectory_mid_move(self):
        self.arm.set_home_target([30.] * 6 + [0.])
        self.tick()
        held = self.arm.get_command_angles()
        self.arm.set_joint_angles(held)
        np.testing.assert_allclose(np.rad2deg(self.tick()[:, 0]), held, atol=1e-12)

    def test_exit_request_cancels_home_before_arrival(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            module = importlib.import_module('rebot_adapter')
        robot = object.__new__(module.RebotAdapter)
        robot.io = SimpleNamespace(arm=self.arm, gripper_deg=0.,
                                   send_joint_positions_deg=self.arm.set_joint_angles)
        robot.q_min, robot.q_max = np.full(6, -3.), np.full(6, 3.)
        def exiting():
            self.tick()
            return self.arm.get_command_angles()[2] > 0.
        with self.assertRaises(InterruptedError):
            robot.move_to_joints(np.full(6, .5), synchronized_home=True,
                                 cancel_requested=exiting)
        held = self.arm.get_command_angles()
        np.testing.assert_allclose(np.rad2deg(self.tick()[:, 0]), held, atol=1e-12)

    def test_zero_return_uses_independent_arm_and_gripper_clocks_except_on_overheat(self):
        start_deg = [-50.3, 29., 22., .9, -25.9, -1.1, 240.7]
        for gripper, thermal in ((240.7, False), (5., False), (240.7, True)):
            with self.subTest(gripper=gripper, thermal=thermal):
                start_deg[-1] = gripper
                start = np.deg2rad(start_deg)
                self.arm.thermal_return_requested = thermal
                self.arm.control_hz = 20.
                self.arm.config = replace(self.arm.config, return_zero=replace(
                    self.arm.config.return_zero, min_time_s=3., max_speed_deg_s=30.,
                    thermal_max_speed_deg_s=30.))
                clock = [0.]
                packets = []
                def advance(seconds):
                    clock[0] += seconds
                def send(positions, **kwargs):
                    packets.append(np.array(positions))
                with patch.object(self.module, 'time', SimpleNamespace(
                        monotonic=lambda: clock[0], perf_counter=lambda: clock[0], sleep=advance)), \
                        patch.object(self.arm, '_read_positions_rad', return_value=start), \
                        patch.object(self.arm, '_read_temperatures_once', return_value=[25.] * 7), \
                        patch.object(self.arm, '_send_mit_positions', side_effect=send):
                    self.arm._safe_return_to_zero()
                slope = 1.875
                arm_time = max(3., slope * 50.3 / 30.)
                grip_time = max(3., slope * gripper / 30.)
                if thermal:
                    arm_time = grip_time = max(arm_time, grip_time)
                ticks = np.ceil(np.array([arm_time] * 6 + [grip_time]) * self.arm.control_hz)
                u = np.minimum(np.arange(1, max(ticks) + 1)[:, None] / ticks, 1.)
                progress = u**3 * (10 - 15*u + 6*u**2)
                np.testing.assert_allclose(packets[:-1], start * (1 - progress), atol=1e-12)
                np.testing.assert_array_equal(packets[-1], np.zeros(7))
                peak_speed = np.max(np.abs(np.diff(np.rad2deg([start, *packets]), axis=0))) * self.arm.control_hz
                self.assertLessEqual(peak_speed, 30.)

    def test_handoff_and_return_respect_lower_thermal_cap(self):
        config = replace(self.arm.config.return_zero, max_speed_deg_s=30.,
                         thermal_max_speed_deg_s=10.)
        plan = self.module.ReturnPlan.build(np.radians([48.] * 6), config, 200.,
                                            thermal=True, handoff=np.radians([54.] * 6))
        self.assertGreater(plan.handoff_steps, 100)
        positions = np.array([54. + weight * (math.degrees(q[0]) - 54.)
                              for q, weight in plan.samples()])
        self.assertAlmostEqual(positions[plan.handoff_steps], 48.)
        self.assertEqual(positions[-1], 0.)
        self.assertLessEqual(np.max(np.abs(np.diff(positions))) * 200., 10.)

    def test_slow_telemetry_never_causes_catch_up_packets(self):
        self.arm.thermal_return_requested = True
        self.arm.control_hz = 50.
        clock = [0.]
        sends = []
        def advance(seconds):
            clock[0] += seconds
        def poll():
            advance(.035)
            return [125.] * 7
        timer = SimpleNamespace(monotonic=lambda: clock[0], perf_counter=lambda: clock[0],
                                sleep=advance)
        with patch.object(self.module, 'time', timer), \
                patch.object(self.arm, '_read_positions_rad', return_value=[.2]*7), \
                patch.object(self.arm, '_read_temperatures_once', side_effect=poll), \
                patch.object(self.arm, '_send_mit_positions',
                             side_effect=lambda *a, **kw: sends.append(clock[0])):
            self.arm._safe_return_to_zero()
        self.assertGreater(len(sends), 100)
        self.assertGreaterEqual(min(np.diff(sends)), .02 - 1e-12)
        self.assertGreater(max(np.diff(sends)), .05)

    def test_follow_exit_keeps_preload_then_transfers_to_gravity(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            adapter_class = importlib.import_module('rebot_adapter').RebotAdapter
        robot = object.__new__(adapter_class)
        robot.io = SimpleNamespace(arm=self.arm, gripper_deg=0.,
                                   send_joint_positions_deg=self.arm.set_joint_angles)
        robot.joint_names = list(range(6))
        robot.model = SimpleNamespace(effortLimit=[36.] * 3 + [14.] * 3,
                                      getJointId=int, joints=[SimpleNamespace(idx_v=i) for i in range(6)])
        robot.gravity_torque = Mock(return_value=np.array([0., -9., 7., 2., 0., 0.]))
        held = np.deg2rad([0., 101.01, 69.43, 8.31, 0., 0., 0.])
        actual = np.deg2rad([0., 104.25, 66.79, 6.28, 0., 0., 0.])
        self.arm.command_positions[:] = held
        self.arm.controller = bridge = Mock()
        motors = self.arm.motors.copy()
        for motor, angle in zip(motors, actual):
            motor.robstride_get_param_f32.return_value = angle
            motor.get_state_snapshot.return_value = SimpleNamespace(
                state=SimpleNamespace(pos=angle), feedback_age_s=0.)
        # Compress the fake trajectory while exercising the full stop worker.
        self.arm.config = replace(self.arm.config, return_zero=replace(
            self.arm.config.return_zero, min_time_s=.65, max_speed_deg_s=400., settle_time_s=0.))
        with RuntimeResources() as resources:
            resources.robot = robot
        for motor, angle in zip(motors[:6], held):
            first = motor.send_mit.call_args_list[0].args
            self.assertEqual(first[0], angle)
            self.assertEqual(first[1], 0.)
            self.assertEqual(first[4], 0.)
        np.testing.assert_allclose([m.send_mit.call_args.args[4] for m in motors],
                                   [0., -8.82, 6.86, 2., 0., 0., 0.])
        self.assertTrue(all(abs(m.send_mit.call_args.args[0]) < 1e-12 for m in motors))
        bridge.disable_all.assert_called_once()
