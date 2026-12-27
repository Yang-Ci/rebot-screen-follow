"""No USB, camera, model or CAN access during diagnostic CLI tests."""
from contextlib import redirect_stderr, redirect_stdout
import io
import os
import subprocess
import sys
import unittest
from unittest.mock import patch

import numpy as np

from tools import doctor


class DetectorProbeTests(unittest.TestCase):
    def test_selected_backend_is_checked_without_camera(self):
        module = 'robot_follow.perception.face_detectors.'
        with patch(module + 'YuNet') as yunet, patch(module + 'mediapipe_detector_type') as mp:
            with patch.dict(os.environ, REBOT_FACE_MODEL='example.onnx'), redirect_stdout(io.StringIO()):
                self.assertIn('example.onnx', doctor.check_detector())
            yunet.assert_called_once_with('example.onnx')
            yunet.return_value.close.assert_called_once()
            mp.assert_not_called()
            with patch.dict(os.environ, REBOT_FACE_MODEL=''), redirect_stdout(io.StringIO()):
                self.assertIn('MediaPipe', doctor.check_detector())
            mp.assert_called_once()
            mp.return_value.assert_not_called()


class DoctorTests(unittest.TestCase):
    def setUp(self):
        def replace(target, attribute, **opts):
            change = patch.object(target, attribute, **opts)
            self.addCleanup(change.stop)
            return change.start()

        self.loader = replace(doctor.sdk, 'load_realsense')
        self.loader.return_value.__file__ = 'mock-sdk'
        self.discovery = replace(doctor.sdk, 'list_d435i', return_value=[
            dict(serial='001', model='d435i', name='D435i'),
            dict(serial='002', model='d435i', name='D435i'),
        ])
        import realsense_camera
        self.open = replace(realsense_camera, 'RealSenseCamera')
        self.cam = self.open.return_value
        self.cam.has_color = True
        self.cam.width, self.cam.height = 3, 2
        self.color = np.zeros((2, 3, 3), dtype=np.uint8)
        self.depth = np.array([[0, 0, 0], [100, 300, 400]], dtype=np.uint16)
        self.cam.get_frames.return_value = self.color, self.depth, .001
        self.detector = replace(doctor, 'check_detector', return_value='mock')
        replace(doctor, 'find_spec', return_value=None)
        replace(doctor.shutil, 'which', return_value=None)

    def invoke(self, *args, status=0):
        out = io.StringIO()
        with redirect_stdout(out), redirect_stderr(out):
            result = doctor.main(args)
        self.assertEqual(result, status, out.getvalue())
        return out.getvalue()

    def test_help_works_without_site_packages(self):
        result = subprocess.run([sys.executable, '-S', str(doctor.ROOT/'tools/doctor.py'), '--help'],
                                env=dict(os.environ, PYTHONUTF8='1'), encoding='utf-8',
                                check=True, capture_output=True)
        for option in ('--camera', '--frames', '--serial'):
            self.assertIn(option, result.stdout)

    def test_local_assets_without_site_packages(self):
        result = subprocess.run([sys.executable, '-S', str(doctor.ROOT/'tools/doctor.py'), '--assets-only'],
                                env=dict(os.environ, PYTHONUTF8='1'), encoding='utf-8',
                                check=True, capture_output=True)
        self.assertIn('18 个六轴显示网格', result.stdout)
        self.loader.assert_not_called()
        self.discovery.assert_not_called()

    def test_environment_only_no_device_access_even_when_checks_fail(self):
        self.assertIn('mock-sdk', self.invoke())
        self.detector.side_effect = ImportError('no OpenCV')
        self.loader.side_effect = RuntimeError('no SDK')
        text = self.invoke('--camera', status=1)
        self.assertIn('no OpenCV', text)
        self.assertIn('no SDK', text)
        self.discovery.assert_not_called()
        self.open.assert_not_called()

    def test_jetson_model_and_mac_hint(self):
        with patch.object(doctor.platform, 'system', return_value='Linux'), \
                patch.object(doctor.Path, 'read_text', return_value='NVIDIA Jetson Orin\0'):
            self.assertEqual(doctor.system_name(), 'Linux (NVIDIA Jetson Orin)')
        with patch.object(sys, 'platform', 'darwin'):
            text = self.invoke()
            self.assertIn('macOS', text)
            self.assertIn('PYTHONPATH', text)

    def test_explicit_device_access_and_positive_count_required(self):
        for args in [('--serial', '001'), ('--frames', '0'), ('--frames', '-2'),
                     ('--frames', '1', '--serial', '')]:
            with self.assertRaises(SystemExit) as failure:
                self.invoke(*args)
            self.assertEqual(failure.exception.code, 2)
        self.discovery.assert_not_called()
        self.open.assert_not_called()

    def test_enumeration_is_stream_free_and_selection_is_unambiguous(self):
        self.assertIn('匹配 2 台', self.invoke('--camera'))
        self.assertIn('匹配 1 台', self.invoke('--camera', '--serial', '001'))
        self.assertIn('--serial', self.invoke('--frames', '3', status=1))
        self.assertIn('999', self.invoke('--frames', '3', '--serial', '999', status=1))
        self.discovery.return_value = []
        self.assertIn('未发现', self.invoke('--camera', status=1))
        self.open.assert_not_called()

    def test_reads_requested_count_by_serial_and_reports_coverage(self):
        self.assertIn('50.0%', self.invoke('--frames', '3', '--serial', '002'))
        self.open.assert_called_once_with(serial='002')
        self.assertEqual(self.cam.get_frames.call_count, 3)
        self.cam.stop.assert_called_once()

    def test_invalid_rgbd_or_exception_always_stops_camera(self):
        self.discovery.return_value = self.discovery.return_value[:1]
        for reply in [(None, None, None), (self.color, self.depth.T, .001),
                      (self.color, self.depth, float('nan')), (self.color, self.depth * 0, .001),
                      (self.color, self.depth.astype(float), .001), RuntimeError('device lost')]:
            self.cam.get_frames.side_effect = [reply]
            self.cam.stop.reset_mock()
            self.invoke('--frames', '1', status=1)
            self.open.assert_called_with(serial='001')
            self.cam.stop.assert_called_once()
        self.cam.has_color = False
        self.cam.stop.reset_mock()
        self.assertIn('红外', self.invoke('--frames', '1', status=1))
        self.cam.stop.assert_called_once()


if __name__ == '__main__':
    unittest.main()
