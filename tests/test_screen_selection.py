import json
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from robot_follow.perception.face_selection import FaceSelector
from robot_follow.presentation.frame_metadata import label_preview, preview_boxes
from robot_follow.runtime.screen_jog import ScreenJog


def face(u, z=1.):
    return dict(u=u, v=60, width=40, height=36, z3d=z, distance=z)


class SelectionTests(unittest.TestCase):
    def test_a_one_frame_lead_or_invalid_depth_does_not_switch(self):
        s = FaceSelector()
        self.assertEqual(s.select([face(20), face(90, 1.05)], 1.)['u'], 20)
        for t, z in ((1.04, .92), (1.08, 0), (1.12, .9), (1.17, .92)):
            self.assertEqual(s.select([face(90, z), face(20)], t)['u'], 20)
        self.assertEqual(s.select([face(90, .9), face(20)], 1.24)['u'], 90)

    def test_unambiguous_crossing_retains_depth_and_manual_selection(self):
        s = FaceSelector()
        s.select([face(40, .78), face(100)], 1.)
        key = s.boxes[1][0]
        s.request(key, 1.18)
        for i in range(1, 9):
            with self.subTest(i=i):
                chosen = s.select([face(100-10*i), face(40+10*i, .78)], 1+i*.04)
                self.assertEqual(chosen['u'], 100-10*i)
                self.assertEqual(chosen['track_id'], key)
        self.assertIsNone(s.select([face(120, .8)], 1.36))
        self.assertIsNone(s.select([face(20)], 1.65))
        self.assertEqual(s.locked, key)
        s.reset()
        self.assertIsNone(s.select([face(20)], 2.))
        s.request(0, 2.2)
        self.assertEqual(s.select([face(20)], 2.1)['u'], 20)
        self.assertNotEqual(s.current, key)

    def test_ambiguous_lock_and_expired_requests(self):
        s = FaceSelector()
        key = s.select([face(100)], 1.)['track_id']
        s.request(key, 1.16)
        self.assertIsNone(s.select([face(99), face(101)], 1.04))
        s.request(0, 1.06)
        s.select([], 1.08)
        self.assertEqual(s.locked, key)

    def test_click_cannot_extend_motion_or_be_replayed_as_a_key(self):
        receive, select = Mock(), Mock()
        jog = ScreenJog(receive=receive, select_face=select)
        receive.return_value = ScreenJog.packet.pack(1.1, 1)
        self.assertEqual(jog.read(1., True), 1)
        receive.return_value = ScreenJog.packet.pack(1.22, ScreenJog.SELECT_FACE + 12)
        self.assertEqual(jog.read(1.08, True), 1)
        self.assertEqual(jog.read(1.23, True), 0)
        select.assert_called_once_with(12, 1.22)
        receive.return_value = ScreenJog.packet.pack(1.4, ScreenJog.SELECT_FACE)
        self.assertEqual(jog.read(1.24, False), 0)
        select.assert_called_with(0, 1.4)

    def test_a_contested_target_never_falls_through_to_a_third_person(self):
        s = FaceSelector()
        key = s.select([face(100)], 4.)['track_id']
        s.request(key, 4.15)
        self.assertIsNone(s.select([face(99), face(101), face(115)], 4.1))
        s = FaceSelector()
        key = s.select([face(80), face(100)], 5.)['track_id']
        s.request(key, 5.15)
        self.assertIsNone(s.select([face(90)], 5.1))

    def test_crowded_frame_tracks_closest_valid_candidates_only(self):
        s = FaceSelector()
        selected = s.select([face(i, 1-i/100.) for i in range(35)], 1.)
        self.assertEqual(selected['u'], 34)
        self.assertEqual(len(s.boxes), 24)

    def test_metadata_belongs_to_one_decodable_frame_and_expires(self):
        original = cv2.imencode('.jpg', np.ones((36, 100, 3), np.uint8))[1].tobytes()
        data = label_preview(original, [(5, 25, 18, 20, 9)], 100, 36, 9.)
        self.assertEqual(json.loads(preview_boxes(data, 9.1)),
                         {'boxes': [[5, .25, .5, .2, .25]], 'turns': 0})
        self.assertIsNone(preview_boxes(original, 9.1))
        self.assertIsNone(preview_boxes(data, 9.5))
        self.assertIsNone(preview_boxes(data[:28], 9.1))
        self.assertEqual(cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR).shape, (36, 100, 3))
