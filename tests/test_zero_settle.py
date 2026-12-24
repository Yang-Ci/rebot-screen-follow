"""Six-axis return tests with simulated feedback and a fake physical controller."""
import contextlib
import importlib
import io
import math
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.control.gravity_sender import GravitySender


def snapshot(i, seq, angle=0., speed=0., age=.001, temp=35.):
    return NS(feedback_age_s=age, feedback_sequence=seq, state=NS(
        pos=math.radians(angle), vel=math.radians(speed), status_code=2,
        arbitration_id=0, can_id=i, t_mos=temp))


class ZeroSettleTests(unittest.TestCase):
    def setUp(self):
        with patch.dict(sys.modules, {'motorbridge': NS(Controller=Mock(side_effect=AssertionError('no CAN')), Mode=Mock)}):
            self.sdk = importlib.import_module('vendor.rebot_control.rebot.controller')
        config = self.sdk.load_config()
        self.arm = self.sdk.ReBotRSMITController(replace(config, motors=config.motors[:6]))
        self.check = self.sdk.ZeroSettle(config.return_zero, 0.)
        self.arm.controller = self.bridge = Mock()
        self.now = 0.
        self.packets = [[] for _ in range(6)]
        self.angle = 1.32
        self.temp = 40.
        self.frozen = False
        self.motors = [NS(send_mit=lambda *args,i=i:self.packets[i].append(args),
                          get_state_snapshot=lambda i=i:self.sample(i), close=Mock(),
                          robstride_get_param_f32=lambda *a, **kw:0.) for i in range(6)]
        self.arm.motors = self.motors.copy()
        self.arm.command_positions[:] = [0.]*6

    def sample(self, i):
        return snapshot(i+1, 0 if self.frozen else len(self.packets[i]),
                        angle=self.angle if i==3 else 0., temp=self.temp)

    def test_needs_fresh_distinct_all_axis_frames_and_continuous_stability(self):
        def feed(i, **kw):
            frames = [snapshot(j, i) for j in range(1,7)]
            frames[-1] = snapshot(6, kw.pop('seq', i), **kw)
            return self.check.observe(frames, i*.01)
        for i in range(1, 30):
            self.assertFalse(feed(i))
        self.assertFalse(feed(30, seq=29))
        self.assertFalse(feed(31, age=.041))
        self.assertFalse(feed(32, angle=1.01))
        self.assertFalse(feed(33, speed=1.1))
        self.assertFalse(feed(34, angle=-.1))
        self.assertFalse(feed(35, angle=.1))
        self.assertIn('仍在移动', self.check.reason)
        self.assertFalse(feed(36, angle=float('nan')))
        for i in range(37, 67):
            self.assertFalse(feed(i))
        self.assertTrue(feed(68))

    def test_staggered_can_replies_do_not_restart_a_stable_window(self):
        for i in range(1, 65):
            frames = [snapshot(j, i) for j in range(1, 7)]
            if i % 2 == 0:
                frames[5] = snapshot(6, i - 1, age=.006)
            verified = self.check.observe(frames, i*.005)
            if i < 61 or i % 2 == 0:
                self.assertFalse(verified)
            if i == 63:
                self.assertTrue(verified)
        # A moving axis on an incomplete sweep must still invalidate the window.
        frames[2] = snapshot(3, 65, speed=2.)
        self.assertFalse(self.check.observe(frames, .325))
        self.assertIsNone(self.check.stable_since)

    def test_fault_and_wrong_motor_id_are_not_stability(self):
        for field, value in [('can_id', 7), ('status_code', 1), ('fault_code', 1), ('arbitration_id', 1<<16)]:
            samples = [snapshot(j, 1) for j in range(1,7)]
            setattr(samples[0].state, field, value)
            with self.assertRaisesRegex(RuntimeError, 'J1'):
                self.check.observe(samples, .01)

    def shutdown(self, on_tick=lambda:None):
        def advance(seconds):
            self.now += seconds
            if self.now > 8.:
                raise RuntimeError('test watchdog')
            on_tick()
        timer = NS(monotonic=lambda:self.now, perf_counter=lambda:self.now, sleep=advance)
        sender = GravitySender(self.arm, clock=timer.monotonic)
        robot = NS(six_axis=True, joint_names=range(6),
                   model=NS(joints=[NS(idx_v=i) for i in range(6)],
                            effortLimit=[36.]*3+[14.]*3, getJointId=int),
                   read_recent_joint_positions=lambda:(np.zeros(6), self.now),
                   gravity_torque=lambda q:np.array([0.,1.3,6.6,1.6,0.,0.]))
        def prepare(*args):
            return sender.prepare_supported_return(*args, robot)
        log = io.StringIO()
        with contextlib.redirect_stdout(log), patch.object(self.sdk, 'time', timer):
            self.arm.stop(wait=True, position_return_factory=prepare)
        self.bridge.disable_all.assert_called_once()
        self.assertNotIn('test watchdog', log.getvalue())
        return log.getvalue()

    def test_one_degree_is_inclusive_for_every_axis(self):
        self.assertEqual(self.check.cfg.zero_tolerance_deg, 1.)
        for i in range(1, 36):
            samples = [snapshot(j, i, angle=(-1.)**j) for j in range(1,7)]
            verified = self.check.observe(samples, i*.01)
        self.assertTrue(verified)
        for j in range(6):
            for sign in (-1., 1.):
                frames = [snapshot(k, 36, angle=sign*1.01 if k==j+1 else 0.) for k in range(1,7)]
                gate = self.sdk.ZeroSettle(self.check.cfg, 0.)
                self.assertFalse(gate.observe(frames, .01))
                self.assertIn(f'J{j+1} 偏差', gate.reason)

    def test_recorded_residuals_disable_without_click_or_static_trim(self):
        # J2/J3/J4 are the last measured values in the 10:42 return log.
        # The other simulated axes are at rest at zero.
        angles = (0., .22, .68, .31, 0., 0.)
        self.sample = lambda i: snapshot(i+1, len(self.packets[i]), angle=angles[i])
        self.arm.zero_release_requested = Mock(side_effect=AssertionError('unexpected manual release'))
        log = self.shutdown()
        self.assertIn('[zero] verified', log)
        self.assertNotIn('[zero] holding', log)
        self.assertIn('Zero sent and hold complete', log)
        self.arm.zero_release_requested.assert_not_called()
        self.assertLess(self.now, 3.9)
        for motor in self.packets:
            self.assertEqual(len(set(motor[702:])), 1)

    def test_bounded_correction_and_stable_feedback_before_disable(self):
        def response():
            # Approximate the remaining static position error under a spring.
            if self.now > 3.51:
                trim = 1.6 - self.packets[3][-1][4]
                self.angle = 1.32 - math.degrees(trim/50.)
        log = self.shutdown(response)
        self.assertIn('[zero] verified', log)
        self.assertIn('Zero sent and hold complete', log)
        self.assertNotIn('[zero] holding', log)
        self.assertLessEqual(self.angle, 1.)
        self.assertGreater(self.now, 4.6)
        self.assertLess(self.now, 6.5)
        packets = np.array(self.packets)[:, 702:]
        np.testing.assert_array_equal(packets[:,:,0], 0.)
        self.assertTrue(np.all(packets[3,:,4] >= 1.2))
        self.assertLessEqual(np.max(abs(np.diff(packets[3,:,4]))), 50*math.radians(.35)*.00501)

    def test_timeout_latches_support_until_explicit_release_even_if_later_at_zero(self):
        tokens = []
        def release(token):
            tokens.append(token)
            self.angle = 0.
            return len(tokens) == 12
        self.arm.zero_release_requested = release
        log = self.shutdown()
        self.assertIn('[zero] holding', log)
        self.assertIn('[zero] manual', log)
        self.assertIn('运动段最长发包间隔', log)
        self.assertNotIn('Zero sent and hold complete', log)
        self.assertEqual(len(set(tokens)), 1)
        self.assertGreater(self.now, 7.)
        self.assertGreater(self.packets[3][-1][4], 1.1)
        self.assertEqual(len(set(self.packets[3][-90:])), 1)

    def test_protections_override_latched_hold(self):
        self.arm.zero_release_requested = lambda _: setattr(self,'temp',140.)
        log = self.shutdown()
        self.assertIn('[zero] holding', log)
        self.assertIn('[thermal] disconnect', log)
        self.assertNotIn('Zero sent and hold complete', log)

    def test_hot_timeout_never_waits_for_manual_release(self):
        def hot_at_zero():
            if self.now >= 3.55:
                self.temp = 125.
        log = self.shutdown(hot_at_zero)
        self.assertIn('高温回零未确认到位', log)
        self.assertNotIn('[zero] holding', log)
        self.assertNotIn('Zero sent and hold complete', log)

    def test_stalled_feedback_aborts_without_success(self):
        self.frozen = True
        log = self.shutdown()
        self.assertIn('100 ms 未更新', log)
        self.assertNotIn('Zero sent and hold complete', log)
        self.assertLess(self.now, 3.7)

    def test_manual_release_requires_current_hold_and_confirmation(self):
        with patch.object(sys, 'path', [str(Path(__file__).resolve().parents[1]/'web'), *sys.path]):
            robot_process = importlib.import_module('robot_process')
        with tempfile.TemporaryDirectory() as tmp:
            robot = robot_process.RobotProcess(tmp)
            robot.process = Mock()
            robot.process.poll.return_value = None
            robot.screen_follow = True
            robot.log_path = Path(tmp)/'controller.log'
            robot.ready_path = Path(tmp)/'.ready'
            token = 'a'*32
            robot.log_path.write_text('[zero] checking confirming\n')
            with self.assertRaises(RuntimeError):
                robot.release_zero(token, True)
            with robot.log_path.open('a') as log:
                log.write(f'[zero] holding {token} waiting\n')
            self.assertEqual(robot.status()['zero_event']['phase'], 'holding')
            with self.assertRaises(ValueError):
                robot.release_zero(token, False)
            with self.assertRaises(RuntimeError):
                robot.release_zero('b'*32, True)
            self.assertTrue(robot.release_zero(token, True)['ok'])
            self.assertEqual(Path(tmp,'.ready.release').read_text(), token)
            with self.assertRaises(FileExistsError):
                robot.release_zero(token, True)
