from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

# The standalone discovery command exposes frontiers directly. Resolve its
# sibling module from source as well when no ROS installation is present.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from revisit import revisit_viewpoints


class RevisitViewpointTests(unittest.TestCase):
    def setUp(self):
        self.grid = np.zeros((50, 70), dtype=int)
        self.entry = SimpleNamespace(failed_pose=(2.05, 2.05, 0.), position=(3.85, 2.05, .4))

    def candidates(self):
        return revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry)

    def test_preferred_changed_view_then_original_pose(self):
        shifted, original = self.candidates()
        self.assertAlmostEqual(shifted.x, 2.25)
        self.assertAlmostEqual(shifted.y, 2.05)
        self.assertAlmostEqual(original.x, 2.05)
        self.assertEqual(shifted.kind, "revisit")
        self.assertGreater(shifted.travel_distance, original.travel_distance)

    def test_short_range_shift_is_backwards_with_camera_standoff(self):
        self.entry.position = (2.85, 2.05, .4)
        choices = self.candidates()
        self.assertEqual(len(choices), 1)
        self.assertLess(choices[0].x, self.entry.failed_pose[0] - .2)
        self.assertGreaterEqual(self.entry.position[0] - choices[0].x, 1.064)

    def test_inflation_rejects_shifted_pose_leaves_original(self):
        self.grid[20, 24] = 100
        choices = self.candidates()
        self.assertEqual(len(choices), 1)
        self.assertAlmostEqual(choices[0].x, self.entry.failed_pose[0])

    def test_disconnected_and_unknown_positions_are_skipped(self):
        self.grid[:, 16] = 100
        self.assertEqual(self.candidates(), [])
        self.grid[:, 16] = 0
        self.grid[:, 20:24] = -1
        self.assertEqual(self.candidates(), [])
