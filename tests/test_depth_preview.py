"""Depth preview uses the current frame and never modifies control inputs."""
import tempfile
import time
import unittest
from pathlib import Path

import cv2
import numpy as np

from web_camera_preview import CameraPreviewWriter, compose_depth_preview


class DepthPreviewTests(unittest.TestCase):
    def setUp(self):
        self.color = np.full((480, 640, 3), 70, dtype=np.uint8)
        self.depth = np.full((480, 640), 500, dtype=np.uint16)
        self.depth[:, :320] = 0

    def test_separate_pane_marks_invalid_pixels_black_and_preserves_inputs(self):
        color, depth = self.color.copy(), self.depth.copy()
        output = compose_depth_preview(self.color, self.depth, .001)
        np.testing.assert_array_equal(self.color, color)
        np.testing.assert_array_equal(self.depth, depth)
        np.testing.assert_array_equal(output[-180, 658], [0, 0, 0])
        self.assertTrue(np.any(output[-180, 1200] != 0))
        np.testing.assert_array_equal(output[-480:, :640], color)

    def test_absent_depth_is_black_not_previous_frame(self):
        output = compose_depth_preview(self.color, None, None)
        self.assertFalse(output[-480:, 640:].any())
        np.testing.assert_array_equal(output[-480:, :640], self.color)

    def test_face_boxes_show_depth_validity_without_covering_centers_or_changing_input(self):
        original = self.color.copy()
        for valid in (True, False):
            with self.subTest(valid=valid), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'camera.jpg'
                writer = CameraPreviewWriter(str(path), fps=10)
                try:
                    writer.submit(self.color, self.depth, .001, face=(400, 210, 60, 70, valid),
                                  other_faces=((200, 210, 60, 70),))
                    end = time.monotonic() + 2.
                    while not path.exists() and time.monotonic() < end:
                        time.sleep(.01)
                    self.assertTrue(path.exists())
                    preview = cv2.imread(str(path))[-480:, :640]
                    self.assertGreater(int(preview[210, 170].min()), 125)
                    self.assertLess(int(preview[210, 200].max()), 90)
                    # Only the outline may be colored. JPEG encoding can vary by a few levels.
                    np.testing.assert_allclose(preview[196:224, 386:414], 70, atol=5)
                    blue, _, red = preview[210, 370]
                    self.assertGreater(int(blue) - int(red) if valid else int(red) - int(blue), 70)
                    np.testing.assert_array_equal(self.color, original)
                finally:
                    writer.close()

    def test_writer_encodes_depth_in_background(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'camera.jpg'
            writer = CameraPreviewWriter(str(path), fps=10)
            try:
                writer.submit(self.color, self.depth, .001)
                end = time.monotonic() + 2.
                while not path.exists() and time.monotonic() < end:
                    time.sleep(.01)
                self.assertTrue(path.exists())
                preview = cv2.imread(str(path))
                self.assertEqual(preview.shape[1], 1280)
                self.assertLess(int(preview[-180, 658].max()), 10)
                self.assertGreater(int(preview[-180, 1200].max()), 20)
            finally:
                writer.close()


if __name__ == '__main__':
    unittest.main()
