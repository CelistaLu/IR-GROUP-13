import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

# The standalone discovery command exposes frontiers directly. Resolve its
# sibling module from source as well when no ROS installation is present.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from revisit import revisit_viewpoints, sign_surface, view_incidence_deg


class FrontalRevisitTests(unittest.TestCase):
    """A board on a mapped wall: go in front of it instead of along the old sightline."""
    def setUp(self):
        self.grid = np.zeros((50, 70), dtype=int)
        self.grid[10, 10:61] = 100  # Wall face at y = 1.1 m; the board faces +y.
        self.sign = (3.5, 1.15, .34)
        # 11-29/12-01 loop runs: failed 1.6 m from the board, 75 deg off its normal.
        angle = math.radians(75.)
        self.failed = (self.sign[0] + 1.6 * math.sin(angle), self.sign[1] + 1.6 * math.cos(angle), 0.)
        self.reach = math.hypot(1.064, -.047) + .25

    def candidates(self, failed=None):
        failed = failed or self.failed
        entry = SimpleNamespace(failed_pose=failed, position=self.sign)
        return revisit_viewpoints(self.grid, .1, (0., 0., 0.), failed[:2], entry)

    def off_normal_deg(self, candidate):
        return math.degrees(math.atan2(abs(candidate.x - self.sign[0]), candidate.y - self.sign[1]))

    def test_surface_normal_points_to_the_side_it_was_seen_from(self):
        (nx, ny), cell = sign_surface(self.grid, .1, (0., 0., 0.), self.sign[:2], self.failed[:2])
        self.assertAlmostEqual(nx, 0., places=6)
        self.assertAlmostEqual(ny, 1., places=6)
        self.assertEqual(cell[0], 10)
        (_, ny), _ = sign_surface(self.grid, .1, (0., 0., 0.), self.sign[:2], (3.5, .3))
        self.assertAlmostEqual(ny, -1., places=6)

    def test_oblique_failure_goes_square_on_first(self):
        choices = self.candidates()
        first = choices[0]
        self.assertEqual(first.kind, "revisit")
        self.assertAlmostEqual(first.x, self.sign[0])
        self.assertAlmostEqual(first.y, self.sign[1] + self.reach)
        self.assertLess(self.off_normal_deg(first), 1.)
        # Faces the board: the board is ahead of the camera, not beside it.
        self.assertLess(abs(math.atan2(math.sin(first.yaw + math.pi / 2), math.cos(first.yaw + math.pi / 2))), .1)
        # The original sightline policy remains as the fallback, ending at the failed pose.
        self.assertAlmostEqual(choices[-1].x, self.failed[0])
        self.assertAlmostEqual(choices[-1].y, self.failed[1])
        frontal = [c for c in choices[:-2]]
        self.assertTrue(all(self.off_normal_deg(c) <= 40. + 1.e-6 for c in frontal))
        self.assertEqual([round(self.off_normal_deg(c)) for c in frontal][:3], [0, 0, 20])

    def test_already_square_on_failure_moves_to_a_different_view(self):
        failed = (self.sign[0], self.sign[1] + self.reach, -math.pi / 2)
        first = self.candidates(failed)[0]
        self.assertGreaterEqual(math.dist((first.x, first.y), failed[:2]), .45 - 1.e-9)
        self.assertAlmostEqual(self.off_normal_deg(first), 20., places=4)

    def test_blocked_square_on_view_uses_the_next_angle(self):
        self.grid[20:30, 33:38] = 100  # A pillar in front of the board.
        first = self.candidates()[0]
        self.assertGreater(self.off_normal_deg(first), 1.)
        self.assertLessEqual(self.off_normal_deg(first), 40. + 1.e-6)

    def test_view_incidence_from_the_mapped_wall(self):
        origin = (0., 0., 0.)
        self.assertAlmostEqual(view_incidence_deg(self.grid, .1, origin, (3.5, 2.5), self.sign[:2]), 0., places=4)
        self.assertAlmostEqual(view_incidence_deg(self.grid, .1, origin, self.failed[:2], self.sign[:2]), 75., places=4)
        self.assertIsNone(view_incidence_deg(np.zeros_like(self.grid), .1, origin, (3.5, 2.5), self.sign[:2]))

    def test_corner_or_free_space_keeps_the_sightline_policy(self):
        self.grid[10:21, 35] = 100  # A second wall through the board: no single surface.
        self.assertIsNone(sign_surface(self.grid, .1, (0., 0., 0.), self.sign[:2], self.failed[:2]))
        shifted = self.candidates()[0]
        # Collinear with the board and the failed pose.
        cross = ((shifted.x - self.sign[0]) * (self.failed[1] - self.sign[1])
                 - (shifted.y - self.sign[1]) * (self.failed[0] - self.sign[0]))
        self.assertAlmostEqual(cross, 0., places=6)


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

    def test_far_failure_is_revisited_within_the_confirmation_range_first(self):
        # 12-03 v3 runs: after far failures the sightline revisit stopped 3.2 m
        # and 4.4 m from the board, so the revisit was another far view.
        self.entry.position = (5.85, 2.05, .4)  # Failed 3.8 m away; no wall line here.
        choices = revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry, max_range_m=2.5)
        ranges = [round(self.entry.position[0] - c.x, 6) for c in choices]
        self.assertEqual(ranges, [2.25, 3.35, 3.8])  # Near shift, far shift, original pose.
        self.assertLessEqual(ranges[0] + .25, 2.5 + 1.e-9)  # Every Nav2 arrival point is near.
        # Without a range the original policy is unchanged.
        plain = revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry)
        self.assertEqual([round(self.entry.position[0] - c.x, 6) for c in plain], [3.35, 3.8])
        # A near failure keeps its order: displaced pose, then the original pose.
        self.entry.position = (3.85, 2.05, .4)
        near = revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry, max_range_m=2.5)
        self.assertEqual([round(self.entry.position[0] - c.x, 6) for c in near], [1.35, 1.8])

    def test_unreachable_near_view_falls_back_to_the_far_one(self):
        self.entry.position = (5.85, 2.05, .4)
        self.grid[14:27, 33:40] = 100  # Blocks the near sightline pose (3.6, 2.05).
        choices = revisit_viewpoints(self.grid, .1, (0., 0., 0.), (1.05, 2.05), self.entry, max_range_m=2.5)
        self.assertEqual([round(self.entry.position[0] - c.x, 6) for c in choices], [3.35, 3.8])

    def test_provisional_sign_only_gets_near_goals_even_when_far_goals_are_reachable(self):
        self.entry.position = (5.85, 2.05, .4)
        self.entry.provisional = True
        choices = self.candidates(arrival_tolerance_m=.25, max_range_m=2.5)
        self.assertEqual(len(choices), 1)
        self.assertAlmostEqual(math.dist((choices[0].x, choices[0].y), self.entry.position[:2]), 2.25)
        self.grid[14:27, 33:40] = 100
        self.assertEqual(self.candidates(arrival_tolerance_m=.25, max_range_m=2.5), [])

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
