"""Screen RGB-D tests using generated pixels, with no model, camera or CAN."""
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from robot_follow.perception.face import FacePipeline, preview_target
from robot_follow.perception.face_detectors import selected_face_model
from robot_follow.perception.face_geometry import detector_image
from robot_follow.runtime.control import RunControl
from robot_follow.runtime.observation import TargetObservation
from robot_follow.runtime.vision import run_vision


def detection(u, v, width=24, height=16, shape=(80, 120)):
    h, w = shape
    box = NS(xmin=(u-width/2)/w, ymin=(v-height/2)/h, width=width/w, height=height/h)
    return NS(location_data=NS(relative_bounding_box=box))


class FaceTrackingTests(unittest.TestCase):
    def setUp(self):
        self.bgr = np.zeros((80, 120, 3), dtype=np.uint8)
        self.depth = np.zeros((80, 120), dtype=np.uint16)
        self.project = Mock(side_effect=lambda u, v, z: (0., 0., z))
        self.detector = Mock()
        self.pipeline = FacePipeline(self.project, self.detector)

    def test_quarter_turns_use_original_sensor_pixels_without_extra_detection(self):
        self.bgr[23, 71] = [10, 20, 30]
        self.depth[20:27, 68:75] = 720
        for angle, x, y in [(0, 71, 23), (90, 23, 48), (-90, 56, 71), (180, 48, 56)]:
            with self.subTest(angle=angle):
                side = abs(angle) == 90
                face = detection(x, y, 16 if side else 24, 24 if side else 16,
                                 (120, 80) if side else (80, 120))
                self.detector.process.return_value.detections = [face]
                result = self.pipeline.process(self.bgr, self.depth, .001, camera_roll_rad=math.radians(angle))
                self.assertEqual(preview_target(result.track), (71, 23, 24, 16, True))
                self.assertEqual(self.project.call_args.args[:2], (71, 23))
                self.assertAlmostEqual(result.track['z3d'], .72)
                np.testing.assert_array_equal(self.detector.process.call_args.args[0][y, x], [30, 20, 10])
                np.testing.assert_array_equal(self.bgr[23, 71], [10, 20, 30])
        self.assertEqual(self.detector.process.call_count, 4)

    def test_boundary_noise_and_missing_orientation(self):
        turns = 0
        for angle, expected in [(47, 0), (52, 1), (44, 1), (39, 0), (-90, 3), (-44, 3),
                                (180, 2), (-179, 2), (math.nan, 0)]:
            _, turns = detector_image(self.bgr, math.radians(angle), turns)
            self.assertEqual(turns, expected)
        upright, turns = detector_image(self.bgr, None, 1)
        self.assertEqual(turns, 0)
        self.assertIs(upright, self.bgr)

    def test_invalid_depth_split_surfaces_and_isolated_pixels_never_get_projected(self):
        self.detector.process.return_value.detections = [detection(60, 40, 48, 48)]
        self.depth[40, 58:63] = 800
        split = np.where(np.indices(self.depth.shape).sum(axis=0) % 2, 750, 1400)
        for depth, scale in [(split, .001), (self.depth, .001), (self.depth, None),
                             (self.depth, math.nan), (self.depth, -1.), (self.depth.T, .001)]:
            result = self.pipeline.process(self.bgr, depth, scale)
            self.assertFalse(result.face_missing)
            self.assertEqual(result.track['z3d'], 0.)
        self.project.assert_not_called()
        # A hole around the exact center may still have good surrounding support.
        self.depth[:] = 920
        self.depth[34:47, 54:67] = 0
        self.assertAlmostEqual(self.pipeline.process(self.bgr, self.depth, .001).track['z3d'], .92)
        self.project.side_effect = lambda u, v, z: (math.nan, 0., z)
        self.assertEqual(self.pipeline.process(self.bgr, self.depth, .001).track['z3d'], 0.)

    def test_malformed_boxes_do_not_count_as_empty_face_frames(self):
        for box in (detection(math.nan, 40), detection(40, math.inf), detection(40, 30, -1, 25)):
            self.detector.process.return_value.detections = [box]
            result = self.pipeline.process(self.bgr, self.depth, .001)
            self.assertIsNone(result.track)
            self.assertFalse(result.face_missing)

    def test_missing_target_does_not_switch_to_similar_distance_bystander(self):
        self.depth[:, :60], self.depth[:, 60:] = 900, 870
        left, right = detection(30, 40), detection(90, 40)

        def process(now, faces):
            self.detector.process.return_value.detections = faces
            with patch('robot_follow.perception.face.time.monotonic', return_value=now):
                return self.pipeline.process(self.bgr, self.depth, .001)

        self.assertEqual(process(1., [left]).pixel, (30, 40))
        gap = process(1.03, [right])
        self.assertIsNone(gap.track)
        self.assertEqual(gap.other_faces, ((90, 40, 24, 16),))
        self.depth[:, :60] = 0
        invalid = process(1.08, [left, right])
        self.assertIsNone(invalid.track)
        self.assertEqual(invalid.other_faces, ((30, 40, 24, 16), (90, 40, 24, 16)))
        self.assertFalse(invalid.face_missing)
        self.assertEqual(process(1.16, [right]).pixel, (90, 40))
        self.depth[:, :60] = 650
        self.assertIsNone(process(1.20, [left]).pixel)
        self.assertEqual(process(1.33, [left]).pixel, (30, 40))

    def test_vision_publishes_camera_frame_id_and_native_preview(self):
        self.detector.process.return_value.detections = [detection(23, 48, 16, 24, (120, 80))]
        self.depth[20:27, 68:75] = 720
        run = RunControl()
        observation = TargetObservation()
        def frames():
            run.quit_requested.set()
            return self.bgr, self.depth, .001
        options = NS(headless=True, stabilize_preview=False, camera_hw_timestamp=False,
                     follow_enabled=False, gripper_enabled=False)
        context = NS(options=options, hand_pipeline=self.pipeline, robot=None, run_control=run,
                     draw_palm=None, draw_landmarks=None, web_shutdown_requested=[False],
                     camera_session=NS(camera=NS(), get_frames=frames), observation=observation,
                     timestamp_calibrator=NS(update=lambda t, now: (now, False)),
                     control_status=dict(camera_roll_rad=math.pi/2, joint_speed=0.), lock=threading.Lock(),
                     preview_writer=Mock(), gripper_mapper=Mock(), startup_gate=None)
        with patch('builtins.print'):
            run_vision(context)
        self.assertEqual(context.preview_writer.submit.call_args.kwargs['face'], (71, 23, 24, 16, True))
        self.assertEqual(observation.frame_fields['frame_id'], 1)
        self.assertEqual(observation.frame_fields['obs_time'], observation.observed_at)
        self.assertTrue(observation.visible)
        # A subsequent detected face with no depth must not publish old 3D coordinates.
        self.depth.fill(0)
        run.quit_requested.clear()
        with patch('builtins.print'):
            run_vision(context)
        self.assertFalse(observation.visible)
        self.assertIsNone(observation.position_cam)
        self.assertIsNone(observation.face_missed_at)
        self.assertEqual(observation.frame_fields['frame_id'], 2)


class YuNetTests(unittest.TestCase):
    def test_no_mediapipe_needed_and_sensor_orientation_is_preserved(self):
        frame = np.zeros((80, 120, 3), dtype=np.uint8)
        frame[23, 71] = [7, 13, 29]
        depth = np.full(frame.shape[:2], 730, dtype=np.uint16)
        row = np.array([[15., 36., 16., 24.] + [0.]*10 + [.97]])
        model = Mock()
        model.detect.side_effect = [(1, None), (1, row), (1, None)]
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)/'face.onnx'
            path.touch()
            with patch.dict(os.environ, REBOT_FACE_MODEL=str(path)), \
                    patch.dict(sys.modules, {'mediapipe': None}), patch.object(cv2, 'FaceDetectorYN', create=True) as factory:
                factory.create.return_value = model
                pipeline = FacePipeline(lambda u, v, z: (0., 0., z))
                factory.create.assert_called_once_with(str(path), '', (640, 480), .9, .3)
                target = pipeline.process(frame, depth, .001, camera_roll_rad=math.pi/2)
                self.assertEqual(preview_target(target.track), (71, 23, 24, 16, True))
                np.testing.assert_array_equal(model.detect.call_args.args[0][48, 23], [7, 13, 29])
                self.assertTrue(pipeline.process(frame, depth, .001, camera_roll_rad=math.pi/2).face_missing)
                model.setInputSize.assert_called_once_with((80, 120))
                pipeline.close()
                self.assertIsNone(pipeline.detector.model)

    def test_missing_or_incompatible_local_model_fails_before_motion(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)/'model.onnx'
            with patch.dict(os.environ, REBOT_FACE_MODEL=str(path)), patch.object(cv2, 'FaceDetectorYN', create=True) as factory:
                with self.assertRaises(FileNotFoundError):
                    FacePipeline(None)
                factory.create.assert_not_called()
                path.touch()
                factory.create.return_value.detect.side_effect = cv2.error('bad output layer')
                with self.assertRaisesRegex(RuntimeError, 'YuNet'):
                    FacePipeline(None)


class ModelSelectionTests(unittest.TestCase):
    def test_clean_checkout_uses_included_yunet_and_preserves_an_existing_setup(self):
        from robot_follow.perception import face_detectors
        with patch.dict(os.environ, {}, clear=True), patch.object(Path, 'is_file', return_value=False):
            with patch.object(face_detectors, 'mediapipe_detector_type', side_effect=RuntimeError('missing')):
                chosen = Path(selected_face_model())
                self.assertEqual(chosen.parent.name, 'face-models')
                self.assertEqual(chosen.suffix, '.onnx')
            with patch.object(face_detectors, 'mediapipe_detector_type', return_value=Mock()):
                self.assertEqual(selected_face_model(), '')
        with patch.dict(os.environ, REBOT_FACE_MODEL=''):
            self.assertEqual(selected_face_model(), '')


if __name__ == '__main__':
    unittest.main()
