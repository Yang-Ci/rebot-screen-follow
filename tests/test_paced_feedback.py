"""Hardware-free checks for paced CAN reads and stale-feedback protection."""
import importlib.util
import sys
import threading
import types
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest import mock

import numpy as np

from robot_follow.control.table_safety import feedback_error
from robot_follow.control.feedback import MotorFeedbackFault
from robot_follow.runtime.diagnostics import ActualFeedbackSampler


class PacedFeedbackTests(unittest.TestCase):
    def test_cached_sampling_recovers_after_three_failures_but_retains_drive_fault(self):
        robot = mock.Mock()
        robot.get_cached_feedback.side_effect = [
            RuntimeError('过期'), RuntimeError('过期'), MotorFeedbackFault('J4 驱动故障'),
            (np.zeros(6), np.zeros(6), 10.)]
        sampler = ActualFeedbackSampler(robot, hz=100, cached=True)
        with mock.patch('robot_follow.runtime.diagnostics.time.monotonic', return_value=10.01):
            for _ in range(3):
                self.assertFalse(sampler.sample_once())
                self.assertIsNone(sampler.snapshot())
            self.assertFalse(sampler._stop.is_set())
            self.assertTrue(sampler.sample_once())
            self.assertIsNotNone(sampler.snapshot())
            self.assertEqual(sampler.take_motor_fault(), 'J4 驱动故障')
            self.assertEqual(sampler.take_motor_fault(), '')

    def test_cached_sampler_preserves_hardware_age_without_requesting_joint_reads(self):
        robot = mock.Mock()
        robot.get_cached_feedback.return_value = (np.zeros(6), np.zeros(6), 10.)
        sampler = ActualFeedbackSampler(robot, hz=100, cached=True)
        with mock.patch('robot_follow.runtime.diagnostics.time.monotonic') as clock:
            clock.return_value = 10.015
            self.assertTrue(sampler.sample_once())
            sample = sampler.snapshot()
            self.assertEqual((sample['time'], sample['rate_hz'], sample['source']), (10., 100., 'cache'))
            clock.return_value = 10.041
            self.assertIsNone(sampler.snapshot())
        robot.get_current_pos.assert_not_called()
        robot.get_paced_feedback.assert_not_called()

    def test_cached_sampler_attaches_native_velocity_when_stamp_matches(self):
        vel = np.array([.1, -.2, .3, 0., -.1, .05])
        robot = types.SimpleNamespace(
            get_cached_feedback=lambda: (np.zeros(6), np.zeros(6), 10.),
            _last_cached_velocity=(10., vel),
        )
        sampler = ActualFeedbackSampler(robot, hz=100, cached=True)
        with mock.patch('robot_follow.runtime.diagnostics.time.monotonic', return_value=10.01):
            self.assertTrue(sampler.sample_once())
            sample = sampler.snapshot()
        np.testing.assert_allclose(sample['velocity'], vel)

    def test_slow_sweep_keeps_five_hz_and_ages_from_start(self):
        robot = types.SimpleNamespace(get_paced_feedback=lambda stop: (np.zeros(6), np.zeros(6)))
        sampler = ActualFeedbackSampler(robot, hz=20, paced=True)
        with mock.patch('robot_follow.runtime.diagnostics.time.monotonic', side_effect=[10., 10.06]):
            self.assertTrue(sampler.sample_once())
        sample = sampler.snapshot()
        self.assertEqual(sample['rate_hz'], 5)
        self.assertAlmostEqual(sample['read_ms'], 60.)
        self.assertEqual(feedback_error(sample, 10.20), '')
        self.assertIn('过期', feedback_error(sample, 10.31))

    def test_failed_sweep_invalidates_previous_snapshot(self):
        reader = mock.Mock(return_value=(np.zeros(6), np.zeros(6)))
        sampler = ActualFeedbackSampler(types.SimpleNamespace(get_paced_feedback=reader), hz=5, paced=True)
        self.assertTrue(sampler.sample_once())
        reader.side_effect = TimeoutError('CAN timeout')
        self.assertFalse(sampler.sample_once())
        self.assertIsNone(sampler.snapshot())

    def test_screen_teaching_uses_checked_mit_replies_without_read_requests(self):
        spec = importlib.util.spec_from_file_location('teach_adapter_test', Path(__file__).resolve().parents[1] / 'rebot_adapter.py')
        module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, {'pinocchio': types.ModuleType('pinocchio')}):
            spec.loader.exec_module(module)
        adapter = module.RebotAdapter.__new__(module.RebotAdapter)
        motors = [mock.Mock() for _ in range(6)]
        for i, motor in enumerate(motors, 1):
            state = types.SimpleNamespace(pos=i/10, status_code=2, arbitration_id=0, can_id=i)
            motor.get_state_snapshot.return_value = types.SimpleNamespace(
                state=state, feedback_age_s=i*.001, feedback_sequence=12+i)
        adapter.io = types.SimpleNamespace(arm=types.SimpleNamespace(motors=motors))
        with mock.patch.object(module.time, 'monotonic', return_value=5.):
            q, stamp, seq = adapter.read_teaching_feedback()
            np.testing.assert_allclose(q, np.arange(1, 7)/10)
            self.assertAlmostEqual(stamp, 4.994)
            self.assertEqual(seq, tuple(range(13, 19)))
            last = motors[-1].get_state_snapshot.return_value
            for obj, key, bad in [(last.state,'status_code',0), (last.state,'arbitration_id',1<<16),
                                  (last.state,'can_id',3), (last,'feedback_age_s',.05)]:
                with mock.patch.object(obj, key, bad), self.assertRaisesRegex(RuntimeError,'J6'):
                    adapter.read_teaching_feedback()
        for motor in motors:
            motor.robstride_get_param_f32.assert_not_called()

    def test_joint_reads_release_lock_and_pair_each_command(self):
        spec = importlib.util.spec_from_file_location('paced_adapter_test', Path(__file__).resolve().parents[1] / 'rebot_adapter.py')
        module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, {'pinocchio': types.ModuleType('pinocchio')}):
            spec.loader.exec_module(module)
        events = []

        class Motor:
            def __init__(self, index):
                self.index = index
            def robstride_get_param_f32(self, parameter, timeout_ms):
                events.append(('read', self.index, parameter, timeout_ms))
                return self.index / 10

        class Arm:
            motors = [Motor(i) for i in range(6)]
            @contextmanager
            def _io_lock_guard(self, timeout):
                events.append(('lock', timeout))
                yield
                events.append(('unlock',))
            def get_command_angles(self):
                events.append(('command',))
                return [180] * 6

        adapter = module.RebotAdapter.__new__(module.RebotAdapter)
        adapter.io = types.SimpleNamespace(arm=Arm())
        stop = threading.Event()
        with mock.patch.object(stop, 'wait', return_value=False) as wait:
            actual, command = adapter.get_paced_feedback(stop)
        np.testing.assert_allclose(actual, np.arange(6) / 10)
        np.testing.assert_allclose(command, np.full(6, np.pi))
        self.assertEqual([event[0] for event in events], ['lock', 'read', 'unlock', 'command'] * 6)
        self.assertEqual(wait.call_count, 5)
        self.assertTrue(all(event[2:] == (0x7019, 50) for event in events if event[0] == 'read'))

    def test_interruption_does_not_publish_partial_sample(self):
        reader = mock.Mock(side_effect=RuntimeError('interrupted'))
        sampler = ActualFeedbackSampler(types.SimpleNamespace(get_paced_feedback=reader), hz=5, paced=True)
        self.assertFalse(sampler.sample_once())
        self.assertIsNone(sampler.snapshot())


if __name__ == '__main__':
    unittest.main()
