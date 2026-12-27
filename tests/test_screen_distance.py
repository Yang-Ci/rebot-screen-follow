"""Distance assistance can only request the existing bounded W/S motion."""
import unittest
from unittest.mock import Mock

import numpy as np

from robot_follow.control.screen_distance import DistanceAssist
from robot_follow.runtime.screen_jog import ScreenJog


class DistanceTests(unittest.TestCase):
    def setUp(self):
        self.assist = DistanceAssist()
        self.origin = np.array([0., 0., .4])
        self.pose = (self.origin.copy(), np.eye(3), None)

    def sample(self, t, point=(0., 0., .75), *, face=5, lock=5, age=.01,
               target=60, forward=(0., 0., 1.), aim=None):
        return self.assist.sample(target, face, lock, point, 10.+t, 10.+t+age,
                                  self.pose, forward, aim=aim)

    def hold(self, point=(0., 0., .75), **kwargs):
        return [self.sample(t, point, **kwargs) for t in (0., .1, .2, .3)]

    def test_wait_for_continuous_distance_then_approach_or_back_up(self):
        self.assertEqual(self.hold(), [0, 0, 0, 1])
        self.assertEqual(self.assist.mode, 'distance_move')
        self.assist = DistanceAssist()
        self.assertEqual(self.hold((0., 0., .4)), [0, 0, 0, -1])

    def test_depth_remains_camera_relative_if_screen_center_is_active(self):
        point = (0., .13, .62)  # raw angle > 10 degrees, distance > 62.5 cm.
        self.assertEqual(self.hold(point, aim=(0., 0., .62)), [0, 0, 0, 1])
        self.assist = DistanceAssist()
        self.assertEqual(self.hold(point), [0]*4)

    def test_missing_lock_wrong_face_expiry_gap_and_nonfinite_are_latched(self):
        for kwargs in (dict(lock=0), dict(face=9), dict(age=.13), dict(age=-.01),
                       dict(target=1), dict(target=70), dict(face=6, lock=6),
                       dict(point=None), dict(point=(0., 0., float('nan'))),
                       dict(point=(0., 0., .85)), dict(forward=(1., 0., 0.))):
            with self.subTest(kwargs=kwargs):
                self.assist = DistanceAssist()
                self.hold()
                self.assertEqual(self.sample(.35, **kwargs), 0)
                self.assertEqual(self.assist.mode, 'distance_stop')
                self.assertEqual(self.sample(.4), 0)
        for stamp in (.02, .45, 6.):
            self.assist = DistanceAssist()
            self.hold()
            self.assertEqual(self.sample(stamp), 0)
            self.assertEqual(self.assist.mode, 'distance_stop')

    def test_deadband_and_change_of_direction_do_not_oscillate(self):
        self.assertFalse(any(self.hold((0., 0., .61))))
        self.assertIn('目标距离', self.assist.message)
        self.assist = DistanceAssist()
        self.hold((0., 0., .63))
        self.assertEqual(self.sample(.35, (0., 0., .57)), 0)
        self.assertIn('越过', self.assist.message)
        self.assertEqual(self.sample(.4, (0., 0., .69)), 0)

    def test_travel_stops_when_command_or_measured_hits_limit(self):
        for index in (0, 1):
            self.assist = DistanceAssist()
            self.hold()
            pair = [self.origin.copy(), self.origin.copy()]
            self.assertTrue(self.assist.within_travel(*pair))
            pair[index][2] += .099
            self.assertFalse(self.assist.within_travel(*pair))
            self.assertEqual(self.assist.mode, 'distance_stop')

    def test_release_or_silence_rejects_late_renewals(self):
        receive = Mock()
        jog = ScreenJog(receive=receive)
        def packet(now, code, enabled=True):
            receive.return_value = jog.packet.pack(now+.19, code)
            return jog.read(now, enabled)
        self.assertEqual(packet(1., 160), 0)
        self.assertEqual(packet(1.02, 60), 60)
        self.assertEqual(packet(1.08, 160), 60)
        self.assertEqual(packet(1.09, 0), 0)
        self.assertEqual(packet(1.12, 160), 0)
        self.assertEqual(packet(1.2, 60), 60)
        self.assertEqual(packet(1.5, 160), 0)
        self.assertEqual(packet(1.6, 70), 70)
        self.assertEqual(packet(1.7, 160), 0)
        self.assertEqual(packet(1.72, 60, False), 0)
        self.assertEqual(packet(1.78, 160), 0)
