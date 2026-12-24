"""Check separating-axis rejection when overlapping AABBs are misleading."""
import sys
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_calf_geometry import box_overlap_depth


class CalfGeometryTests(unittest.TestCase):
    def test_rotated_thin_boxes_require_all_separating_axes(self):
        c = np.sqrt(.5)
        orientation = np.array([[c, -c, 0], [c, c, 0], [0, 0, 1]])
        half = np.array([1., .05, .05])
        self.assertLessEqual(box_overlap_depth(np.zeros(3), orientation, half,
                                              np.array([0., .4, 0.]), orientation, half), 0)
        self.assertGreater(box_overlap_depth(np.zeros(3), orientation, half,
                                            np.array([.02, .02, 0.]), orientation, half), 0)


if __name__ == '__main__':
    unittest.main()
