"""Desktop direction is opt-in and accepts only new, live completion events."""
import ctypes
from unittest import TestCase
from unittest.mock import Mock, patch

from tools import screen_orientation as display


class OrientationTests(TestCase):
    def test_only_one_new_fresh_event_in_the_original_session(self):
        turns = display.SessionTurns()
        event = dict(session=30., sequence=2, turn=-1, fresh=True)
        self.assertIsNone(turns.observe({}))
        self.assertIsNone(turns.observe(event))
        self.assertIsNone(turns.observe(event))
        self.assertEqual(turns.observe(dict(event, sequence=3, turn=0)), 0)
        self.assertIsNone(turns.observe(dict(event, sequence=4, fresh=False)))
        self.assertIsNone(turns.observe(dict(event, sequence=4)))
        self.assertIsNone(turns.observe(dict(event, sequence=6)))
        self.assertIsNone(turns.observe(dict(event, sequence=True)))
        self.assertEqual(turns.observe(dict(event, sequence=7)), -1)
        with self.assertRaises(RuntimeError):
            turns.observe(dict(event, session=31., sequence=8))

    def test_device_validation_and_separate_arguments(self):
        for backend, output in [('xrandr','--output'), ('wlr-randr',''), ('windows','DISPLAY1'),
                                ('displayplacer','a+b'), ('xrandr','DP-2 --auto')]:
            with self.assertRaises(ValueError):
                display.command(backend, output, 90)
        self.assertEqual(display.command('xrandr','HDMI-1',90), ['xrandr','--output','HDMI-1','--rotate','left'])
        self.assertEqual(display.command('wlr-randr','DP-2',0), ['wlr-randr','--output','DP-2','--transform','normal'])
        self.assertEqual(display.command('displayplacer','E12-FFF',270), ['displayplacer','id:E12-FFF degree:270'])
        with self.assertRaises(ValueError):
            display.command('displayplacer','E12-FFF',360)

    def test_windows_preserves_the_specific_device_and_tests_before_changes(self):
        self.assertEqual(ctypes.sizeof(display.DisplayMode),220)
        self.assertEqual(display.DisplayMode.orientation.offset,84)
        self.assertEqual(display.DisplayMode.width.offset,172)
        output = r'\\.\DISPLAY2'
        api = Mock()
        def mode(device, flag, ptr):
            self.assertEqual(device.value, output)
            self.assertEqual(flag, -1)
            ptr._obj.width, ptr._obj.height = 1920, 1080
            return True
        def change(device, ptr, hwnd, flags, extra):
            self.assertEqual(device.value, output)
            self.assertEqual((ptr._obj.width,ptr._obj.height,ptr._obj.orientation), (1080,1920,3))
            return 0
        api.EnumDisplaySettingsW.side_effect = mode
        api.ChangeDisplaySettingsExW.side_effect = change
        display.set_windows(output,270,api)
        self.assertEqual([call.args[3] for call in api.ChangeDisplaySettingsExW.call_args_list], [2,0])
        api.ChangeDisplaySettingsExW.reset_mock()
        api.ChangeDisplaySettingsExW.side_effect = [-2]
        with self.assertRaises(RuntimeError):
            display.set_windows(output,90,api)
        self.assertEqual(api.ChangeDisplaySettingsExW.call_count,1)

    @patch.object(display.time, 'sleep')
    @patch.object(display, 'apply')
    @patch.object(display, 'get_status')
    def test_watch_is_dry_by_default_and_requires_explicit_mapping(self, status, apply, sleep):
        events = [dict(session=50.,sequence=i,turn=t,fresh=True) for i,t in enumerate([0,1,0,-1])]
        status.side_effect = events+[KeyboardInterrupt()]
        self.assertEqual(display.main(['--watch']),0)
        apply.assert_not_called()
        status.side_effect = events+[KeyboardInterrupt()]
        self.assertEqual(display.main(['--watch','--apply','--backend','xrandr','--output','DP-1',
                                      '--positive','270']),0)
        self.assertEqual([c.args for c in apply.call_args_list],
                         [('xrandr','DP-1',v) for v in (270,0,90)])
