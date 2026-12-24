import importlib.util
from pathlib import Path
import sys
import types
from unittest.mock import patch
import threading
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np

from robot_follow.runtime.gravity_session import GravitySession


class FakeRobot:
    def __init__(self):
        self.q = np.zeros(6)
        self.bad = False
        self.arm = SimpleNamespace(_send_mit_positions=Mock(), shutdown_started=False,
            target_lock=threading.RLock(), target_positions=[0.]*7, command_positions=[0.]*7,
            motor_count=7, motors=[SimpleNamespace(send_mit=Mock()) for _ in range(7)],
            config=SimpleNamespace(motors=[SimpleNamespace(kp=50., kd=3.) for _ in range(7)]),
            _io_lock_guard=lambda timeout: nullcontext())
        self.io = SimpleNamespace(arm=self.arm)
        self.joint_names = [f'joint{i}' for i in range(6)]
        self.model = SimpleNamespace(effortLimit=np.array([36.]*3 + [14.]*3),
            joints=[SimpleNamespace(idx_v=i) for i in range(6)],
            getJointId=lambda name: int(name[-1]))
        self.q_min, self.q_max = np.full(6, -2.), np.full(6, 2.)
        self.stop = Mock()
    def get_paced_feedback(self, event):
        if self.bad: raise TimeoutError('CAN lost')
        return self.q.copy(), self.q.copy()
    def is_stopping(self): return False
    def gravity_torque(self, q): return np.array([0., 1., 2., 1., 0., 0.])
    def tcp_pose_and_jacobian(self, q, offset): return np.array([.1, .1, .3]), None, np.eye(6)


class ScreenStartupTests(unittest.TestCase):
    """Exercise the real cache gate and teaching handoff with six simulated MIT replies."""
    def setUp(self):
        spec = importlib.util.spec_from_file_location(
            'teach_startup_adapter', Path(__file__).resolve().parents[1] / 'rebot_adapter.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'pinocchio': types.ModuleType('pinocchio')}):
            spec.loader.exec_module(module)
        self.now = 10.
        self.initial_age = .0493
        self.ready_at = [10.008] + [10.004]*5
        self.fault = False
        self.robot = FakeRobot()
        self.robot.six_axis = True
        self.arm = self.robot.arm
        self.arm.motor_count = 6
        for items in (self.arm.motors, self.arm.config.motors,
                      self.arm.command_positions, self.arm.target_positions):
            items.pop()
        self.original = self.arm._send_mit_positions
        for i, motor in enumerate(self.arm.motors):
            motor.get_state_snapshot = lambda i=i: self.reply(i)
        adapter = module.RebotAdapter.__new__(module.RebotAdapter)
        adapter.io = self.robot.io
        adapter.six_axis = True
        self.adapter = adapter
        self.arm.get_command_angles = lambda: [0.] * 6
        self.robot.read_teaching_feedback = adapter.read_teaching_feedback
        self.session = GravitySession(self.robot, clock=lambda: self.now)
        module.time = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)

    def advance(self, delay):
        self.assertIs(self.arm._send_mit_positions, self.original)
        self.assertIsNone(self.session.sender.snapshot)
        self.now += delay

    def reply(self, i):
        fresh = self.now >= self.ready_at[i]
        state = SimpleNamespace(can_id=i+1, status_code=2, arbitration_id=int(self.fault)<<16,
                                pos=.01 if fresh else .25)
        age = .001 if fresh else self.initial_age + self.now - 10.
        return SimpleNamespace(state=state, feedback_age_s=age, feedback_sequence=5+int(fresh))

    def test_waits_for_all_six_after_initial_synchronous_read(self):
        for age in (.0493, .0497, .0548):
            with self.subTest(age=age):
                self.initial_age = age
                self.session.start()
                self.assertTrue(self.session.attached)
                self.assertGreaterEqual(self.now, self.ready_at[0])
                self.assertAlmostEqual(self.session.last_sample, self.now-.001)
                np.testing.assert_allclose(self.session.sender.snapshot[1], .01)
                self.assertEqual(len(self.session.recent), 1)
                self.session.stop()
                self.assertIs(self.arm._send_mit_positions, self.original)
                self.session = GravitySession(self.robot, clock=lambda: self.now)
                self.now = 10.

    def test_stuck_axis_times_out_without_attaching(self):
        self.ready_at[0] = float('inf')
        with self.assertRaisesRegex(TimeoutError, 'J1'):
            self.session.start()
        self.assertAlmostEqual(self.now, 10.100)
        self.assertFalse(self.session.attached)
        self.assertIsNone(self.session.sender.snapshot)

    def test_screen_follow_requires_fresh_matched_running_axes(self):
        self.adapter.verify_screen_feedback(np.full(6, .01))
        self.assertGreaterEqual(self.now, self.ready_at[0])
        self.now = 10.
        with self.assertRaisesRegex(RuntimeError, '0.5°'):
            self.adapter.verify_screen_feedback(np.zeros(6))
        self.fault = True
        with self.assertRaisesRegex(RuntimeError, '驱动故障'):
            self.adapter.get_cached_feedback()

    def test_screen_return_preserves_position_support_and_blends_six_axes(self):
        previous = np.radians([16.,57.10,38.89,22.65,-6.93,-1.89])
        actual = np.radians([16.,58.12,36.43,20.17,-6.93,-1.89])
        self.robot.read_recent_joint_positions = Mock(return_value=(actual, self.now))
        sender = self.session.sender
        send = sender.prepare_supported_return(previous, actual, self.now, self.robot).send_return
        for elapsed, weight in [(0., 0.), (.25, .5), (.5, 1.)]:
            self.now = 10. + elapsed
            sent = send(actual, lock_timeout=.1)
            self.assertEqual(len(sent), 6)
            np.testing.assert_allclose(sent, previous + weight * (actual - previous))
            torques = [m.send_mit.call_args.args[4] for m in self.arm.motors]
            np.testing.assert_allclose(torques, weight*np.array([0., .98, 1.96, 1., 0., 0.]))
        self.robot.read_recent_joint_positions.side_effect = RuntimeError('stale')
        for elapsed, expected in [(.6, 1.), (.85, .5), (1.1, 0.)]:
            self.now = 10. + elapsed
            send(np.zeros(6), lock_timeout=.1)
            self.assertAlmostEqual(self.arm.motors[3].send_mit.call_args.args[4], expected)
        self.assertIn('stale', sender.return_warning)
        with self.assertRaisesRegex(ValueError, '不匹配'):
            sender.prepare_supported_return(previous, np.zeros(7), self.now, self.robot)
        with self.assertRaisesRegex(ValueError, '偏差'):
            sender.prepare_supported_return(previous, actual+1., self.now, self.robot)

    def test_cancellation_or_drive_fault_aborts_before_handoff(self):
        with self.assertRaises(InterruptedError):
            self.session.start(cancelled=lambda: self.now >= 10.003)
        self.assertLess(self.now, self.ready_at[0])
        self.fault = True
        with self.assertRaisesRegex(RuntimeError, '驱动故障'):
            self.session.start()
        self.assertFalse(self.session.attached)
        self.assertIs(self.arm._send_mit_positions, self.original)

    def test_slow_first_solve_cannot_attach_stale_feedback(self):
        self.robot.gravity_torque = lambda q: self.advance(.041) or np.zeros(6)
        with self.assertRaisesRegex(RuntimeError, '接管前已过期'):
            self.session.start()
        self.assertIsNone(self.session.sender.snapshot)
        self.assertIs(self.arm._send_mit_positions, self.original)


class GravitySessionTests(unittest.TestCase):
    def test_six_axis_teach_lock_and_return_without_gripper(self):
        robot = FakeRobot()
        robot.six_axis = True
        arm = robot.arm
        session = GravitySession(robot, clock=lambda: self.now)
        with self.assertRaises(RuntimeError):
            session.start()
        arm.motor_count = 6
        for items in (arm.motors, arm.config.motors, arm.target_positions, arm.command_positions):
            items.pop()
        self.now = 0.
        robot.read_teaching_feedback = lambda **kwargs: (robot.q.copy(), self.now, (round(self.now*200),)*6)
        robot.get_paced_feedback = Mock(side_effect=AssertionError('unexpected CAN read'))
        publisher = Mock()
        session.publisher = publisher
        session.start()
        for i in range(1, 27):
            self.now = i * .04
            session.step()
            arm._send_mit_positions([0.]*6)
        self.assertEqual(publisher.offer.call_args.args[0]['home_ready'], 1)

        def return_zero():
            arm.shutdown_started = True
            arm.thermal_return_requested = arm.emergency_disconnect_requested = False
            self.assertEqual(len(arm._send_mit_positions([0.]*6, lock_timeout=.1)), 6)
        robot.stop.side_effect = return_zero
        session.stop()
        self.assertFalse(session.attached)
        for motor in arm.motors:
            self.assertEqual(motor.send_mit.call_count, 27)


    def setUp(self):
        self.robot = FakeRobot()
        self.time = 1.
        self.publisher = SimpleNamespace(offer=Mock())
        self.session = GravitySession(self.robot, self.publisher, clock=lambda: self.time)

    def start_screen(self):
        self.robot.six_axis = True
        arm = self.robot.arm
        arm.motor_count = 6
        for items in (arm.motors, arm.config.motors, arm.target_positions, arm.command_positions):
            items.pop()
        self.seq = (5,)*6
        self.stamp = self.time - .002
        self.robot.read_teaching_feedback = lambda **kwargs: (self.robot.q.copy(), self.stamp, self.seq)
        self.robot.get_paced_feedback = Mock(side_effect=TimeoutError('io_lock'))
        self.session = GravitySession(self.robot, self.publisher, clock=lambda: self.time)
        self.session.start()

    def test_partial_cache_never_advances_teaching_or_home_stability(self):
        self.start_screen()
        before = self.session.sender.snapshot
        self.time += .012
        self.seq = (6,)*5 + (5,)
        self.assertIsNone(self.session.step())
        self.assertIs(before, self.session.sender.snapshot)
        self.assertEqual(len(self.session.recent), 1)
        self.time += .010
        self.stamp = self.time - .004
        self.seq = (7,)*6
        self.assertEqual(self.session.step(), 'STARTUP')
        self.assertEqual(self.session.policy.last, self.stamp)
        self.assertEqual(self.session.sender.snapshot[0], self.stamp)
        self.robot.get_paced_feedback.assert_not_called()
        self.time += .041
        with self.assertRaisesRegex(RuntimeError, '40 ms'):
            self.session.step()
        self.assertTrue(self.session.sender.fault.is_set())
        self.assertEqual(self.publisher.offer.call_args.args[0]['fb_valid'], 0)
        with self.assertRaisesRegex(RuntimeError, '40 ms'):
            self.session.stop()
        self.robot.stop.assert_not_called()

    def test_new_replies_after_control_gap_still_trip_watchdog(self):
        self.start_screen()
        self.time += .12
        self.seq = (30,)*6
        self.stamp += .12
        with self.assertRaisesRegex(RuntimeError, '关节反馈超时.*120.0 ms'):
            self.session.step()
        self.assertTrue(self.session.sender.fault.is_set())

    def test_reordered_sequence_stops_teaching(self):
        self.start_screen()
        self.seq = (7,)*5 + (4,)
        self.stamp += .01
        self.time += .01
        with self.assertRaisesRegex(RuntimeError, '序号回退'):
            self.session.step()
        self.assertTrue(self.session.sender.fault.is_set())

    def test_commands_and_safe_handoff(self):
        original = self.robot.arm._send_mit_positions
        self.session.start()
        self.assertIsNot(self.robot.arm._send_mit_positions, original)
        self.time += .05
        self.robot.q[0] = .01
        self.session.step()
        self.robot.arm._send_mit_positions([0.]*7)
        self.assertEqual(self.robot.arm.motors[0].send_mit.call_count, 1)
        self.session.stop()
        self.assertIs(self.robot.arm._send_mit_positions, original)
        self.assertAlmostEqual(self.robot.arm.command_positions[0], .01)
        self.robot.stop.assert_called_once()

    def test_capture_ready_requires_a_window_of_stable_feedback(self):
        self.session.start()
        for _ in range(14):
            self.time += .05
            self.session.step()
        row = self.publisher.offer.call_args.args[0]
        self.assertEqual(row['gravity_state'], 'LOCKED')
        self.assertEqual(row['home_ready'], 1)
        self.robot.q[0] = .02
        self.time += .05
        self.session.step()
        self.assertEqual(self.publisher.offer.call_args.args[0]['home_ready'], 0)

    def test_feedback_failure_latches_fault_without_fabricating_stop_pose(self):
        self.session.start()
        self.robot.bad = True
        self.time += .05
        with self.assertRaises(TimeoutError): self.session.step()
        self.assertTrue(self.session.sender.fault.is_set())
        self.robot.arm._send_mit_positions([0.]*7)
        self.assertEqual(self.robot.arm.motors[0].send_mit.call_args.args[-1], 0.)
        with self.assertRaises(TimeoutError): self.session.stop()
        self.assertTrue(self.session.attached)
        self.robot.stop.assert_not_called()

    def test_torque_limit_failure_never_attaches(self):
        self.robot.gravity_torque = lambda q: np.full(6, 100.)
        with self.assertRaisesRegex(ValueError, '力矩'): self.session.start()
        self.assertFalse(self.session.attached)

    def test_teaching_ignores_soft_limits_and_height_in_both_directions(self):
        self.robot.q_min[1:3] = np.deg2rad(10.)
        self.robot.tcp_pose_and_jacobian = lambda q, offset: (
            np.array([.9, .9, .1]), None, np.eye(6))
        self.session.start()
        self.time += .05
        self.robot.q[1:3] = np.deg2rad(5.)
        self.session.step()
        self.time += .05
        self.robot.q[1:3] = np.deg2rad(-3.)
        self.session.step()
        for _ in range(18):
            self.time += .05
            self.session.step()
        self.assertEqual(self.publisher.offer.call_args.args[0]['home_ready'], 1)


if __name__ == '__main__': unittest.main()
