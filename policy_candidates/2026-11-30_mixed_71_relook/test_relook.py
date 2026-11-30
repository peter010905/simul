"""Run with the built candidate workspace sourced."""
import math
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from osp_mission.bearing_advance import BearingAdvance
from osp_mission.marker_pair import decode


class Grid:
    def __init__(self):
        self.cells = np.ones((41, 41), dtype=bool)

    def index(self, x, y):
        return round(20 + 4*y), round(20 + 4*x)

    def inside(self, row, col):
        return 0 <= row < 41 and 0 <= col < 41

    def line_clear(self, origin, point, allow_unknown=False):
        return True


class RelookTest(unittest.TestCase):
    def setUp(self):
        self.model = BearingAdvance()
        self.grid = Grid()

    def observe(self, ident, stamp, pixels, angle=0.):
        self.model.observe(dict(id=ident, stamp=stamp, origin_odom=(0., 0.),
                                yaw_odom=angle, pixels=pixels), stamp)

    def choose(self, now=11., blocked=False):
        valid = self.grid.cells
        return self.model.choose(self.grid, self.grid, valid, valid,
                                 np.ones(valid.shape), (0., 0., 0.), (0., 0., 0.),
                                 set(), now, 180., lambda goal: blocked)

    def test_tiny_native_proposal_does_not_become_a_recognised_id(self):
        quad = np.float32([[[15, 15], [21, 15], [21, 21], [15, 21]]])
        tiny = []
        with (patch.object(cv2.aruco, "detectMarkers",
                           side_effect=[([quad], np.array([[37]]), []), ([], None, [])]),
              patch("osp_mission.marker_pair.printed_pattern_matches", return_value=True)):
            corners, ids = decode(np.zeros((40, 40), np.uint8), None, tiny=tiny)
        self.assertEqual(corners, [])
        self.assertIsNone(ids)
        self.assertEqual([(i, size) for i, _, size in tiny], [(37, 6.)])

    def test_consistency_expiry_and_navigation_veto(self):
        self.observe(37, 10., 6.)
        self.observe(37, 10.3, 5.)
        self.assertIsNone(self.choose())
        self.observe(37, 10.5, 5., angle=math.pi/2)
        self.assertIsNone(self.choose())
        for t in (11., 11.3, 11.5):
            self.observe(37, t, 6.)
        self.assertIsNotNone(self.choose(now=12.))
        self.assertIsNone(self.choose(now=12., blocked=True))
        self.assertIsNone(self.choose(now=42.))

    def test_priority_and_weak_budget(self):
        for t in (10., 10.3, 10.5):
            self.observe(7, t, 6.)
            self.observe(8, t, 6.)
            self.observe(9, t, 11.)
        self.assertEqual(self.choose()['bearing_advance_id'], 9)
        del self.model.supported[9]
        self.model.dispatched(self.choose())
        self.assertIsNone(self.choose())
        for t in (11., 11.3, 11.5):
            self.observe(9, t, 11.)
        self.assertEqual(self.choose(now=12.)['bearing_advance_id'], 9)


if __name__ == "__main__":
    unittest.main()
