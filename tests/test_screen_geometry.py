"""Screen frame and swept envelope, using synthetic poses and the project STL."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np

from robot_follow.configuration.screen_geometry import ROOT, load_geometry, validate_geometry
from robot_follow.control.screen_geometry import ScreenGeometry, _rotation
from robot_follow.control.screen_roll import ScreenRoll
from web.telemetry import state_from_row


def pose(height, rotation, sign=-1):
    j = np.eye(6)
    j[3:, 5] = sign*rotation[:, 2]
    return np.array([.1, 0., height]), rotation, j


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.data = json.loads((ROOT/'config/screen_geometry.json').read_text(encoding='utf-8'))
        self.axes = _rotation([0, 0, 90])
        self.geometry = ScreenGeometry(self.data, self.axes)

    def test_model_reference_and_calibration_validation(self):
        with TemporaryDirectory() as root:
            path = Path(root)/'config'
            path.mkdir()
            (path/'screen_geometry.json').write_text(json.dumps(self.data))
            self.assertFalse(load_geometry(root)['measured'])
            local = path/'screen_geometry.local.json'
            local.write_text(json.dumps(dict(self.data, measured=True)))
            self.assertTrue(load_geometry(root)['measured'])
            local.write_text('{"oops": 0}')
            with self.assertRaises(ValueError):
                load_geometry(root)
        for key, value in [('panel_size_mm', [0, 100, 12]), ('clearance_mm', 0),
                           ('camera_rpy_deg', [math.nan, 0, 1]), ('measured', 1),
                           ('rgb_offset_mm', [0, 0, True]), ('table_height_mm', -100)]:
            with self.assertRaises(ValueError):
                validate_geometry(dict(self.data, **{key: value}))

    def test_corrected_ray_stays_centered_in_horizontal_and_vertical_orientations(self):
        for distance in (.4, .6, 1., 1.5):
            raw = np.array([0., .13, distance-.00755])
            np.testing.assert_allclose(self.geometry.aim(raw), [0., 0., distance], atol=1e-12)
            self.assertEqual(raw[1], .13)
        for roll in (0, 90, -90, 180):
            camera = _rotation([0, 0, roll]) @ self.axes
            geometry = ScreenGeometry(self.data, camera)
            np.testing.assert_allclose(camera @ geometry.aim((.12, .13, .6)),
                                       camera @ [.12, 0., .60755], atol=1e-12)
        tilted = ScreenGeometry(dict(self.data, camera_rpy_deg=[0, 5, 0]), self.axes)
        aimed = tilted.aim(tilted.alignment.T @ (np.array([0., 0., .6]) - tilted.shift))
        np.testing.assert_allclose(aimed, [0., 0., .6], atol=1e-12)

    def test_real_stl_is_inside_bracket_envelope(self):
        path = ROOT/'models/wrist_camera/vesa75-d435i/B601_RS_VESA75_D435i_5mm.stl'
        mesh = np.frombuffer(path.read_bytes(), offset=84, dtype=[('f', '<f4', (12,)), ('n', '<u2')])
        vertices = mesh['f'][:, 3:].reshape(-1, 3)
        np.testing.assert_allclose(vertices.min(axis=0), [-45, -45, 0])
        np.testing.assert_allclose(vertices.max(axis=0), [45, 142, 5])

    def test_home_sweep_checks_interior_poses_and_invalid_feedback(self):
        start, end = np.zeros(6), np.full(6, .1)
        self.assertGreater(self.geometry.check_sweep(lambda q: pose(.5, np.eye(3)), start, end)[0], .4)
        for invalid in (-1., float('nan')):
            with self.assertRaisesRegex(ValueError, '净空'):
                self.geometry.check_sweep(lambda q: pose(invalid if .04 < q[0] < .06 else .5,
                                                         np.eye(3)), start, end)
        with self.assertRaisesRegex(ValueError, '角度'):
            self.geometry.check_sweep(Mock(), start, [float('inf')]*6)

    def test_exact_arc_has_lower_interior_corner_and_rejects_motion(self):
        geometry = ScreenGeometry(dict(self.data, panel_size_mm=[400, 240, 16]), self.axes)
        start = pose(.25, _rotation([0, -90, 0]))
        end = pose(.25, start[1] @ _rotation([0, 0, -90]))
        for endpoint in (start, end):
            self.assertGreater(geometry.clearance(endpoint)[0], geometry.margin)
        low, part = geometry.roll_clearance(start, math.pi/2)
        self.assertAlmostEqual(low, .25-math.hypot(.2, .12))
        self.assertEqual(part, '屏幕')
        robot = Mock(q_min=np.full(6, -2.), q_max=np.full(6, 2.))
        roll = ScreenRoll()
        for _ in range(3):
            roll.tick(robot, 0., 0., .01, .2, check_path=lambda goal: geometry.check_roll(
                ((start, 0.), (pose(.26, start[1]), 0.)), goal))
        self.assertIn('净空', roll.message)
        self.assertEqual(roll.mode, 'roll_limit')
        robot.set_screen_j6.assert_not_called()

    def test_analytic_roll_matches_dense_sweep_both_directions(self):
        rng = np.random.default_rng(4)
        for angle in (-165, -90, 0, 45, 90, 170):
            rotation = _rotation(rng.uniform(-180, 180, 3))
            base = pose(.38, rotation)
            exact = self.geometry.roll_clearance(base, math.radians(angle))[0]
            sampled = min(self.geometry.clearance(pose(.38, rotation @ _rotation([0, 0, -d])))[0]
                          for d in np.linspace(0, angle, 401))
            self.assertLessEqual(exact, sampled+1e-12)
            self.assertAlmostEqual(exact, sampled, delta=2e-6)

    def test_downward_edge_slows_before_tcp_does(self):
        geometry = ScreenGeometry(dict(self.data, panel_size_mm=[450, 240, 16]), self.axes)
        nominal = pose(.4, _rotation([0, -90, 0]) @ _rotation([0, 0, 90]))
        near = pose(.26, nominal[1])
        dq = np.array([0., 0., -.04, 0., 0., 0.])
        scale, reason = geometry.guard((nominal, near), dq)
        self.assertGreater(scale, 0.)
        self.assertLess(scale, 1.)
        self.assertFalse(reason)
        self.assertEqual(geometry.guard((near,), -dq), (1., ''))
        self.assertIn('桌面', geometry.guard((pose(.25, nominal[1]),), dq)[1])

    def test_mos_torque_and_gap_expire_with_actual_sample(self):
        row = dict(fb_valid='1', q_cmd_valid='1', fb_age_ms='8', fb_rate_hz='100',
                   hand_mode='face', table_gap_mm='196.25', lowest_part='相机')
        row.update({f'{prefix}_{i}': str(val) for prefix, val in [('q_act', .1), ('q_cmd', .2),
                    ('torque_nm', -.3), ('mos_c', 60)] for i in range(1,7)})
        state = state_from_row(ROOT, row, .05)
        self.assertEqual(state['torque_nm'], [-.3]*6)
        self.assertEqual(state['mos_c'], [60.]*6)
        self.assertEqual(state['lowest_part'], '相机')
        self.assertNotIn('mos_c', state_from_row(ROOT, row, .27))
        row['mos_c_1'] = 'nan'
        self.assertNotIn('mos_c', state_from_row(ROOT, row, .04))
