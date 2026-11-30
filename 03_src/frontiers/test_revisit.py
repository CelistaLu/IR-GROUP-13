import math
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

    def candidates(self, **params):
        # Geometry of the original policy: a goal reached exactly (no tolerance).
        params.setdefault("arrival_tolerance_m", 0.)
        return revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry, **params)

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

    def test_worst_nav2_arrival_still_moves_and_keeps_range(self):
        # Branch run 11-29: a 0.2 m goal inside the 0.25 m Nav2 tolerance
        # ended 8 mm from the failed pose. Plan for every arrival point instead.
        tolerance, min_base = .25, math.hypot(1.064, -.047)
        for sign_x, forward in ((3.85, True), (3.45, False)):
            with self.subTest(sign_distance=sign_x - 2.05):
                self.entry.position = (sign_x, 2.05, .4)
                choices = revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry)
                self.assertEqual(len(choices), 2)  # Displaced pose, then the original pose.
                shifted = choices[0]
                self.assertEqual(shifted.x > self.entry.failed_pose[0], forward)
                for k in range(72):
                    angle = k * math.pi / 36
                    ax = shifted.x + tolerance * math.cos(angle)
                    ay = shifted.y + tolerance * math.sin(angle)
                    self.assertGreaterEqual(math.dist((ax, ay), self.entry.failed_pose[:2]), .2 - 1.e-9)
                    self.assertGreaterEqual(math.dist((ax, ay), self.entry.position[:2]), min_base - 1.e-9)
                self.assertAlmostEqual(choices[1].x, self.entry.failed_pose[0])
        with self.assertRaises(ValueError):
            self.candidates(arrival_tolerance_m=-.1)
