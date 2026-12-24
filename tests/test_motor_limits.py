"""Current-zero HOME and J6 travel regressions. No SDK or bus access."""
from copy import deepcopy
import json
import math
import tempfile
import unittest

import numpy as np

from robot_follow.configuration.joint_limits import j6_limits, motor_limits
from robot_follow.runtime.home_profiles import save_profile, validate_home_pose


class MotorLimitTests(unittest.TestCase):
    def setUp(self):
        self.lower = np.radians([-160, 0, 0, -90, -90, -180])
        self.upper = np.radians([160, 180, 180, 90, 90, 180])
        self.cal = dict(zero_changed_at='current',
                        j1_j5_limit_shift_rad=[-.02, -.002, 0., .001, 0.],
                        j6_travel=dict(zero_changed_at='current', min_deg=-90, max_deg=90))
        self.home = np.radians([0, 24, 24, 6, 1, -1.34])
        self.workspace = dict(min=[-1, -1, 0], max=[1, 1, 1], max_radius=1)

    def test_repeated_checks_and_model_alignment_do_not_change_bounds(self):
        lower, upper = self.lower.copy(), self.upper.copy()
        for offset in (185.47, -174.53, 0., 720.):
            self.cal['joint_offset_rad'] = [0.]*5 + [math.radians(offset)]
            before = deepcopy(self.cal)
            for _ in range(3):
                lo, hi = motor_limits(self.lower, self.upper, self.cal)
                np.testing.assert_allclose(np.degrees([lo[5], hi[5]]), [-80, 80])
                np.testing.assert_allclose(lo[:5], lower[:5] + math.radians(10) + [.02,.002,0,0,0])
                np.testing.assert_allclose(hi[:5], upper[:5] - math.radians(10) - [0,0,0,.001,0])
            self.assertEqual(self.cal, before)
        np.testing.assert_array_equal(self.lower, lower)
        np.testing.assert_array_equal(self.upper, upper)

    def test_current_zero_travel_intersects_narrower_urdf(self):
        self.cal['j6_travel']['min_deg'] = -60
        bounds = j6_limits(self.cal, math.radians(-180), math.radians(75))
        np.testing.assert_allclose(np.degrees(bounds), [-50, 65])

    def test_invalid_or_stale_travel_cannot_expand_range(self):
        for change in (dict(zero_changed_at='old'), dict(min_deg=-10), dict(max_deg=0),
                       dict(max_deg=float('inf')), dict(min_deg=True)):
            cal = deepcopy(self.cal)
            cal['j6_travel'].update(change)
            with self.assertRaises(ValueError):
                motor_limits(self.lower, self.upper, cal)
        del self.cal['j6_travel']
        with self.assertRaises(ValueError):
            motor_limits(self.lower, self.upper, self.cal)

    def test_home_at_limits_and_round_trip_preserve_encoder_angles(self):
        lo, hi = motor_limits(self.lower, self.upper, self.cal)
        def validate(q):
            return validate_home_pose(q, lo, hi, lambda _: [0, 0, .3], self.workspace)
        for sign in (1, -1):
            q = self.home.copy()
            q[5] = math.radians(sign*80)
            validate(q)
            q[5] = math.radians(sign*80.01)
            with self.assertRaisesRegex(ValueError, 'J6'):
                validate(q)
        with tempfile.TemporaryDirectory() as folder:
            saved = self.home.copy()
            for _ in range(3):
                pose, tcp = validate(saved)
                path = save_profile(folder, '屏幕', pose, tcp)
                saved = json.loads(path.read_text())['home_joint_pos']
                np.testing.assert_array_equal(saved, self.home)
