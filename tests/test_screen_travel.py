"""HOME planning uses local kinematics only. No USB, sockets or hardware adapters."""
from importlib.util import find_spec
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from robot_follow.control.screen_travel import KinematicArm, estimate_travel, validate_path


class ForecastInputs(unittest.TestCase):
    def test_bad_home_or_unconfirmed_calibration_is_rejected_without_loading_pinocchio(self):
        with self.assertRaisesRegex(ValueError, '行程'):
            KinematicArm(None, {}, np.zeros(3))
        with self.assertRaisesRegex(ValueError, '零位'):
            KinematicArm(None, dict(j6_travel=True, zero_changed_at='test',
                                    joint_offset_rad=[float('nan')]*6), np.zeros(3))
        arm = SimpleNamespace(q_min=-np.ones(6), q_max=np.ones(6), fk=Mock())
        for home in ([0.]*5, [float('nan')]*6, [0.,0.,0.,0.,0.,1.1]):
            with self.assertRaises(ValueError):
                validate_path(arm, Mock(), home, Mock())
        arm.fk.assert_not_called()

    def test_parked_margin_does_not_waive_the_home_tcp_floor(self):
        arm = SimpleNamespace(q_min=-np.ones(6), q_max=np.ones(6),
                              fk=lambda q:(np.array([0.,0.,.21]),None,None))
        settings = SimpleNamespace(workspace_min=-np.ones(3), workspace_max=np.ones(3), workspace_radius=.5)
        with self.assertRaisesRegex(ValueError, '桌面'):
            validate_path(arm, Mock(), np.zeros(6), settings)


@unittest.skipUnless(find_spec('pinocchio') is not None, 'Pinocchio only needed for the physical URDF')
class ForecastModel(unittest.TestCase):
    def test_coarse_forecast_matches_100_hz_reference_and_preserves_input(self):
        from tools.build_screen_replay import ROOT, HOME, simulator, FollowConfiguration, ServoSettings
        from robot_follow.control.screen_geometry import ScreenGeometry
        config = FollowConfiguration()
        config.apply_follow_cfg(config.load_follow_cfg(ROOT/'config/follow.yaml'))
        settings = ServoSettings.from_configuration(config)
        axes = np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        data = json.loads((ROOT/'config/screen_geometry.json').read_text(encoding='utf-8'))
        geometry = ScreenGeometry(data, axes, config.tool_offset)
        arm = simulator(config.tool_offset)
        home = HOME.copy()
        def simulate(dt):
            arm.dt = dt
            return estimate_travel(arm, geometry, home, settings, axes, 8, config.max_vel_cart)
        estimate, reference = simulate(.03), simulate(.01)
        self.assertEqual(estimate['roll']['degrees'], 90)
        self.assertGreater(estimate['path_gap_mm'], 30)
        self.assertEqual(set(estimate['directions']), {'forward','back','up','down'})
        for key, value in estimate['directions'].items():
            self.assertEqual(value['reason'], reference['directions'][key]['reason'])
            self.assertGreater(value['mm'], 0)
            self.assertAlmostEqual(value['mm'], reference['directions'][key]['mm'], delta=3)
        np.testing.assert_array_equal(home, HOME)
        json.dumps(estimate, allow_nan=False)
