"""Offline RealSense import, selection and aligned format tests."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from realsense_camera import RealSenseCamera
from robot_follow.hardware import realsense_sdk as sdk


def device(serial, name='Intel RealSense D435I', profiles=()):
    sensor = NS(get_stream_profiles=lambda: profiles)
    return NS(get_info={'name': name, 'serial': serial}.__getitem__,
              query_sensors=lambda: [sensor],
              first_depth_sensor=lambda: NS(get_depth_scale=lambda: .001))


def bindings(*devices):
    return NS(context=lambda: NS(query_devices=lambda: devices),
              config=Mock(), pipeline=Mock(), align=Mock(),
              camera_info=NS(name='name', serial_number='serial'),
              stream=NS(color=1, depth=2, infrared=3),
              format=NS(z16=1, bgr8=2, rgb8=3, y8=4),
              distortion=NS(none=0, brown_conrady=1, modified_brown_conrady=2))


def profile(format_id, fps=30):
    return NS(stream_type=lambda: 1, format=lambda: format_id, fps=lambda: fps,
              as_video_stream_profile=lambda: NS(width=lambda: 2, height=lambda: 1))


class RealSenseTests(unittest.TestCase):
    def test_sdk_import_wheel_and_nested_source_build(self):
        rs = bindings()
        with patch.object(sdk.importlib, 'import_module', return_value=rs) as loader:
            self.assertIs(sdk.load_realsense(), rs)
            loader.assert_called_once_with('pyrealsense2')
        with patch.object(sdk.importlib, 'import_module', side_effect=[NS(), rs]) as loader:
            self.assertIs(sdk.load_realsense(), rs)
            loader.assert_called_with('pyrealsense2.pyrealsense2')

    def test_platform_diagnostics_preserve_cause(self):
        for platform, hint in [('darwin', 'macOS'), ('linux', 'Jetson'), ('win32', 'Windows')]:
            with self.subTest(platform=platform), patch.object(sdk.sys, 'platform', platform):
                failure = OSError('ABI mismatch')
                with patch.object(sdk.importlib, 'import_module', side_effect=failure):
                    with self.assertRaisesRegex(RuntimeError, hint) as raised:
                        sdk.load_realsense()
                    self.assertIs(raised.exception.__cause__, failure)
                with self.assertRaisesRegex(RuntimeError, f'Viewer.*{hint}'):
                    sdk.select_d435i(bindings(), None)

    def test_discovery_and_auto_selection_exclude_other_models(self):
        rs = bindings(device('1', 'RealSense D435'), device('2'), device('3', 'D435iX'))
        with patch.object(sdk, 'load_realsense', return_value=rs):
            self.assertEqual(sdk.list_d435i(), [
                dict(model='d435i', name='Intel RealSense D435I', serial='2')])
        self.assertEqual(sdk.select_d435i(rs, None)[2], '2')
        with self.assertRaises(ValueError):
            sdk.select_d435i(rs, '1')
        with self.assertRaisesRegex(RuntimeError, 'missing'):
            sdk.select_d435i(rs, 'missing')
        rs.pipeline.assert_not_called()

    def test_multiple_matching_devices_require_serial_before_open(self):
        rs = bindings(device('1'), device('2'))
        with patch('realsense_camera.load_realsense', return_value=rs):
            with self.assertRaisesRegex(RuntimeError, '多台'):
                RealSenseCamera()
        rs.pipeline.assert_not_called()
        self.assertEqual(sdk.select_d435i(rs, '2')[2], '2')

    def test_rgb_only_profile_converts_to_bgr_and_rejects_unaligned_depth(self):
        for bgr_fps in (15, 30):
            with self.subTest(bgr_fps=bgr_fps):
                camera = device('target', profiles=[profile(3), profile(2, bgr_fps)])
                rs = bindings(device('other'), camera)
                pipeline = rs.pipeline.return_value
                active = pipeline.start.return_value
                active.get_device.return_value = camera
                stream = active.get_stream.return_value.as_video_stream_profile.return_value
                stream.get_intrinsics.return_value = NS(
                    width=2, height=1, fx=1., fy=1., ppx=1., ppy=.5, model=0, coeffs=[0.]*5)
                frames = rs.align.return_value.process.return_value
                color = frames.get_color_frame.return_value
                color.get_data.return_value = np.array([[[1, 2, 3], [4, 5, 6]]], np.uint8)
                color.get_timestamp.return_value = 1000.
                color.get_frame_timestamp_domain.return_value = 'sensor'
                depth = frames.get_depth_frame.return_value
                depth.get_data.return_value = np.array([[100, 200]], np.uint16)
                with patch('realsense_camera.load_realsense', return_value=rs):
                    cam = RealSenseCamera(width=2, height=1, serial='target')
                color_format = rs.format.bgr8 if bgr_fps == 30 else rs.format.rgb8
                rs.config.return_value.enable_device.assert_called_once_with('target')
                rs.config.return_value.enable_stream.assert_any_call(1, 2, 1, color_format, 30)
                rs.align.assert_called_once_with(rs.stream.color)
                image, z, scale = cam.get_frames(latest_only=False)
                np.testing.assert_array_equal(image[0, 0], [1, 2, 3] if bgr_fps == 30 else [3, 2, 1])
                np.testing.assert_array_equal(z, [[100, 200]])
                self.assertEqual(scale, .001)
                self.assertEqual(cam.get_last_frame_timing(), (1., 'sensor'))
                depth.get_data.return_value = np.array([[100]], np.uint16)
                self.assertEqual(cam.get_frames(latest_only=False), (None, None, None))
                self.assertEqual(cam.get_last_frame_timing(), (None, ''))
                pipeline.start.assert_called_once()
                cam.stop()
                pipeline.stop.assert_called_once()


if __name__ == '__main__':
    unittest.main()
