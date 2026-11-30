"""Regression check for the tiny-quad pattern gate in .71.2."""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from osp_mission.marker_pair import decode


class VerifiedPatternTest(unittest.TestCase):
    def test_unprinted_quad_creates_no_hint(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
        quad = np.float32([[[15, 15], [21, 15], [21, 21], [15, 21]]])
        tiny = []
        with patch.object(cv2.aruco, "detectMarkers",
                          side_effect=[([quad], np.array([[37]]), []), ([], None, [])]):
            _, ids = decode(np.full((40, 40), 255, dtype=np.uint8), dictionary, tiny=tiny)
        self.assertEqual(tiny, [])
        self.assertIsNone(ids)


if __name__ == "__main__":
    unittest.main()
