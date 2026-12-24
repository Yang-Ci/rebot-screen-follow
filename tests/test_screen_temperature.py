"""Exercise the six-axis SDK, shutdown worker and dashboard without CAN."""
import contextlib
import importlib
import io
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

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
        for motor in self.motors:
            motor.get_state.return_value = SimpleNamespace(t_mos=35.)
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
