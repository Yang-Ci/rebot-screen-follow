"""Exercise the six-axis SDK, shutdown worker and dashboard without CAN."""
import contextlib
import importlib
import io
import sys
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.control.gravity_sender import GravitySender
from web.thermal_events import ThermalEvents


class ScreenTemperatureTests(unittest.TestCase):
    def setUp(self):
        bridge = SimpleNamespace(Controller=Mock(side_effect=AssertionError("no CAN")), Mode=Mock)
        with patch.dict(sys.modules, {'motorbridge': bridge}):
            self.sdk = importlib.import_module('vendor.rebot_control.rebot.controller')
        config = self.sdk.load_config()
        self.arm = self.sdk.ReBotRSMITController(replace(config, motors=config.motors[:6]))
        self.arm.controller = self.bridge = Mock()
        self.motors = [Mock() for _ in range(6)]
        self.arm.motors = self.motors.copy()
        for index, motor in enumerate(self.motors, 1):
            motor.get_state.return_value = SimpleNamespace(t_mos=35., can_id=index,
                status_code=2, arbitration_id=0, vel=0., pos=0.)
            motor.get_state_snapshot.side_effect = lambda m=motor: SimpleNamespace(
                state=m.get_state.return_value, feedback_age_s=.001,
                feedback_sequence=m.send_mit.call_count)
            motor.robstride_get_param_f32.return_value = .1
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log = Path(tmp.name) / 'controller.log'
        self.events = ThermalEvents()

    def read_once(self, value, axis=6, during_return=None):
        motor = self.motors[axis-1]
        motor.get_state.return_value.t_mos = value
        clock = [0.]
        def sleep(dt):
            clock[0] += dt
            if during_return is not None:
                motor.get_state.return_value.t_mos = during_return
        timer = SimpleNamespace(monotonic=lambda: clock[0], perf_counter=lambda: clock[0], sleep=sleep)
        with self.log.open('a') as log, contextlib.redirect_stdout(log), \
                patch.object(self.sdk, 'time', timer), \
                patch.object(self.arm.worker_stop_event, 'wait', side_effect=[False, True]):
            self.arm._temperature_loop()
            if self.arm.shutdown_started:
                self.assertTrue(self.arm.shutdown_done_event.wait(3))
        return self.events.read(self.log, not self.arm.shutdown_started)

    def screen_robot(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            adapter = importlib.import_module('rebot_adapter').RebotAdapter
        robot = object.__new__(adapter)
        robot.io = SimpleNamespace(arm=self.arm)
        robot.six_axis = True
        robot.joint_names = list(range(6))
        robot.model = SimpleNamespace(effortLimit=[36.] * 3 + [14.] * 3, getJointId=int,
                                      joints=[SimpleNamespace(idx_v=i) for i in range(6)])
        robot.gravity_torque = lambda q: np.array([0., -4., 5., 1., 0., 0.])
        robot.read_recent_joint_positions = lambda: (np.full(6, .1), time.monotonic())
        self.arm.thermal_return_factory = robot._prepare_position_return
        self.arm.command_positions[:] = [.09] * 6
        return robot

    def test_thermal_and_normal_return_send_identical_support_and_motion(self):
        robot = self.screen_robot()
        clock = [0.]
        timer = SimpleNamespace(monotonic=lambda: clock[0], perf_counter=lambda: clock[0],
                                sleep=lambda dt: clock.__setitem__(0, clock[0] + dt))
        with patch.object(self.sdk, 'time', timer), patch.object(self.arm, 'stop') as stop:
            robot.stop_from_position_hold()
            self.arm._safe_return_to_zero(stop.call_args.kwargs['position_return_factory'])
        normal = [[c.args for c in m.send_mit.call_args_list] for m in self.motors]
        for motor in self.motors:
            motor.send_mit.reset_mock()
        self.arm.command_positions[:] = [.09] * 6
        self.assertEqual(self.read_once(125.)['action'], 'return')
        hot = np.array([[c.args for c in m.send_mit.call_args_list] for m in self.motors])
        np.testing.assert_array_equal(hot, normal)
        end = int(.5 * self.arm.control_hz)
        t = np.linspace(0., 1., end + 1)
        blend = 10*t**3 - 15*t**4 + 6*t**5
        np.testing.assert_allclose(hot[2, :end+1, 0], .09 + .01*blend)
        np.testing.assert_allclose(hot[2, :end+1, 4], 4.9*blend, atol=1e-12)
        steps = int(3. * self.arm.control_hz)
        u = np.linspace(0., 1., steps + 1)
        expected = -.1 * .40 * 30. * u**2 * (1. - u)**2 / 3.
        np.testing.assert_array_equal(hot[[0, 1, 2, 4, 5], :, 1], 0.)
        np.testing.assert_array_equal(hot[3, :end+1, 1], 0.)
        np.testing.assert_allclose(hot[3, end:end+steps+1, 1], expected, atol=1e-12)
        np.testing.assert_array_equal(hot[3, end+steps:, 1], 0.)
        self.assertIn('J4 速度前馈峰值 -1.43°/s', self.log.read_text())
        self.assertTrue(np.all(np.diff(hot[:, end:, 0]) <= 0.))
        np.testing.assert_array_equal(hot[:, -1, 0], 0.)
        self.bridge.disable_all.assert_called_once()

    def test_return_velocity_respects_torque_margin_and_feedback_failure(self):
        robot = self.screen_robot()
        gravity = np.zeros(6)
        robot.gravity_torque = lambda q: gravity
        sender = GravitySender(self.arm, clock=lambda: 2.)
        sender.prepare_supported_return([.1]*6, [.1]*6, 1., robot)

        def sent(velocity):
            sender.send_return([.05]*6, weight=1., remaining_s=1.,
                               j4_velocity=velocity, lock_timeout=.1)
            return self.motors[3].send_mit.call_args.args[1]

        self.assertEqual(sent(.04), 0.)
        self.assertEqual(sent(np.nan), 0.)
        self.assertAlmostEqual(sent(-.2), np.deg2rad(-3.))
        gravity[3] = -6.95
        self.assertAlmostEqual(sent(-.04), -.01)
        robot.read_recent_joint_positions = Mock(side_effect=RuntimeError('stale'))
        self.assertEqual(sent(-.04), 0.)
        self.assertIsNotNone(sender.return_fallback)
        robot.read_recent_joint_positions = lambda: (np.full(6, .1), 2.)
        self.assertEqual(sent(-.04), 0.)

    def test_thermal_stop_during_teaching_keeps_last_packet_and_can_abort_handoff(self):
        robot = self.screen_robot()
        self.arm.telemetry_hz = 10.
        sender = GravitySender(self.arm, clock=lambda: 1.)
        command = dict(position=[.098]*6, torque=[1.]*6, kp=[12.]*6, kd=[1.]*6)
        sender.publish(command, 1.)
        sender.attach(robot)
        self.arm._send_mit_positions([.1]*6)
        sender.publish(dict(command, torque=[2.]*6), 1.)
        self.assertEqual(self.read_once(125., during_return=140.)['action'], 'disconnect')
        packets = self.motors[2].send_mit.call_args_list
        self.assertEqual(packets[0], packets[1])
        self.assertGreater(packets[-1].args[4], 1.)
        self.assertLess(len(packets), self.arm.control_hz * .5)
        self.assertTrue(self.arm.emergency_disconnect_requested)
        self.assertNotIn('最后零位指令', self.log.read_text())
        self.bridge.disable_all.assert_called_once()
        sender.finish_return()
        self.assertEqual(self.arm.thermal_return_factory, robot._prepare_position_return)

    def test_invalid_handoff_does_not_block_thermal_return(self):
        self.screen_robot()
        self.arm.command_positions[:] = [1.5] * 6
        self.assertEqual(self.read_once(125.)['action'], 'return')
        self.assertIn('无法交接重力补偿', self.log.read_text())
        for motor in self.motors:
            self.assertTrue(all(c.args[4] == c.args[1] == 0. for c in motor.send_mit.call_args_list))
            self.assertEqual(motor.send_mit.call_args.args[0], 0.)
        self.bridge.disable_all.assert_called_once()

    def test_return_uses_fresh_mos_cache_and_polls_again_if_stale(self):
        for motor in self.motors:
            motor.get_state_snapshot.side_effect = None
            motor.get_state_snapshot.return_value = SimpleNamespace(
                feedback_age_s=.005, state=SimpleNamespace(t_mos=125.))
        self.assertFalse(self.arm._return_overheated())
        for motor in self.motors:
            motor.request_feedback.assert_not_called()
        self.motors[1].get_state_snapshot.return_value.feedback_age_s = .05
        self.motors[1].get_state.return_value.t_mos = 140.
        self.assertTrue(self.arm._return_overheated())
        self.motors[1].request_feedback.assert_called_once()

    def test_hot_reply_is_not_discarded_when_another_axis_is_missing(self):
        for m in self.motors:
            m.get_state_snapshot.side_effect = None
        self.motors[0].get_state_snapshot.return_value = None
        self.motors[1].get_state_snapshot.return_value = SimpleNamespace(
            feedback_age_s=.005, state=SimpleNamespace(t_mos=140.))
        self.assertTrue(self.arm._return_overheated())
        self.motors[0].request_feedback.assert_not_called()

    def test_warning_is_latched_per_axis_with_two_degree_hysteresis(self):
        self.assertIsNone(self.read_once(114.9))
        self.assertEqual(self.read_once(115.), {'action':'warning', 'joint':'J6', 'celsius':115.})
        self.assertEqual(self.read_once(124.9, 2)['joint'], 'J2')
        self.assertEqual(self.read_once(113., 2)['joint'], 'J2')
        self.assertEqual(self.read_once(112.9, 2)['joint'], 'J6')
        self.assertEqual(self.read_once(float('nan'))['joint'], 'J6')
        self.assertIsNone(self.read_once(112.9))
        self.assertEqual(self.log.read_text().count('[thermal] warning'), 2)
        self.assertFalse(self.arm.shutdown_started)
        self.bridge.disable_all.assert_not_called()

    def test_threshold_starts_thermal_return_then_disables(self):
        self.assertEqual(self.read_once(125., 3), {'action':'return', 'joint':'J3', 'celsius':125.})
        self.assertTrue(self.arm.thermal_return_requested)
        self.assertIn('Zero sent and hold complete', self.log.read_text())
        for motor in self.motors:
            self.assertGreater(motor.send_mit.call_count, 1)
            self.assertEqual(motor.send_mit.call_args.args[0], 0.)
        self.bridge.disable_all.assert_called_once()
        self.assertEqual(self.events.read(self.log, False)['action'], 'return')
        self.assertIsNone(self.events.read(self.log.with_name('next.log'), True))

    def test_disconnect_precedes_return(self):
        self.motors[0].get_state.return_value.t_mos = 125.
        self.assertEqual(self.read_once(140., 4), {'action':'disconnect', 'joint':'J4', 'celsius':140.})
        self.assertTrue(self.arm.emergency_disconnect_requested)
        self.assertFalse(self.arm.return_to_zero_requested)
        for motor in self.motors:
            motor.send_mit.assert_not_called()
        self.bridge.disable_all.assert_called_once()

    def test_emergency_during_return_overrides_return_banner(self):
        self.assertEqual(self.read_once(125., during_return=140.)['action'], 'disconnect')
        self.assertNotIn('Zero sent and hold complete', self.log.read_text())
        self.bridge.disable_all.assert_called_once()

    def test_dashboard_waits_for_whole_event(self):
        self.log.write_bytes(b'normal log\n[thermal] warning J5 11')
        self.assertIsNone(self.events.read(self.log, True))
        with self.log.open('ab') as log:
            log.write(b'6.0\n')
        self.assertEqual(self.events.read(self.log, True)['celsius'], 116.)
        self.assertIsNone(self.events.read(self.log, False))
