"""Public replay invariants, without an installed motion stack or camera."""
import json
import math
import unittest

from tools.pack_replay import build, WEB


class ReplayTests(unittest.TestCase):
    def test_chapter_timing_and_axis_isolation(self):
        data = json.loads((WEB/'screen-replay.json').read_text(encoding='utf-8'))
        rows, fps = data['samples'], data['fps']
        self.assertEqual(len(rows), 46*fps+1)
        self.assertEqual([c[0] for c in data['chapters']], [0, 2, 6, 11, 13, 16, 20, 33])
        self.assertTrue(all(row[:6] == rows[0][:6] for row in rows[:2*fps]))
        self.assertTrue(all(row[:5] == rows[-1][:5] for row in rows[20*fps:]))
        self.assertAlmostEqual(rows[-1][5], rows[20*fps][5], places=5)
        self.assertAlmostEqual(abs(rows[32*fps][5]-rows[-1][5]), math.pi/2, places=5)
        self.assertGreater(rows[13*fps][8], 60)
        self.assertGreater(rows[18*fps][8], 50)
        for before, after in zip(rows, rows[1:]):
            self.assertLessEqual(max(abs(a-b) for a,b in zip(before[:6],after[:6]))*fps,
                                 math.radians(15.01))

    def test_bundle_is_local_and_has_no_robot_endpoints(self):
        page = build()
        self.assertNotIn('script src=', page)
        self.assertNotIn('/api/robot/', page)
        self.assertIn('data:application/xml;base64,', page)
        self.assertIn('data:application/json;base64,', page)
        self.assertNotIn('config/home_profiles', page)
