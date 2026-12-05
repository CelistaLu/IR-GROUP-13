from dataclasses import replace
import math
import unittest

import numpy as np

from frontier_core import reachable_geometry, world_to_grid
from wall_view import WallSettings, WallViews, point_visible


class WallViewTests(unittest.TestCase):
    def setUp(self):
        self.settings = WallSettings(cam_x=0., cam_y=0.)
        self.grid = np.zeros((56, 64), dtype=np.int8)
        self.grid[12:44, 36] = 100
        self.res, self.origin = .05, (0., 0., 0.)
        self.pose = (.60, 1.40, 0.)
        self.target, self.normal = (1.80, 1.40), (-1., 0.)

    def views(self, grid=None, **params):
        view = WallViews(replace(self.settings, **params))
        view.update_map(self.grid if grid is None else grid, self.res, self.origin, self.pose[:2])
        return view

    def visible(self, pose=None, normal=None):
        return point_visible(self.grid, self.res, self.origin, pose or self.pose, self.target,
                             normal or self.normal, self.settings, (28, 36))

    def test_depth_rejects_both_near_and_far_samples(self):
        self.assertTrue(self.visible())
        for x in (.39, .81):
            self.assertFalse(self.visible((x, 1.4, 0.)))

    def test_horizontal_bearing_and_oblique_incidence_are_independent(self):
        self.assertFalse(self.visible((.60, 1.4, math.radians(19))))
        self.assertFalse(self.visible(normal=(-.5, math.sqrt(.75))))
        self.assertTrue(self.visible(normal=(-.7, math.sqrt(.51))))

    def test_occlusion_and_unknown_space_block_visibility(self):
        for value in (100, -1):
            self.grid[27:30, 22] = value
            self.assertFalse(self.visible())

    def test_no_fresh_image_no_credit_and_opposite_sides_are_independent(self):
        view = self.views()
        self.assertEqual(view.observe(self.pose, False), 0.)
        self.assertEqual(view.summary()["wall_seen_m"], 0.)
        self.assertGreater(view.observe(self.pose, True), 0.)
        self.assertEqual(view.observe(self.pose, True), 0.)
        self.assertTrue(all(n[0] < 0 for i, n in zip(view.ids, view.normals) if i in view.seen))
        self.assertGreater(view.observe((3.05, 1.4, math.pi), True), 0.)

    def test_map_resize_and_small_wall_drift_preserve_seen_lengths(self):
        view = self.views()
        view.observe(self.pose, True)
        old = view.summary()
        bigger = np.pad(self.grid, ((2, 0), (5, 0)), constant_values=0)
        # Original map+padding and a physical 5 cm shift of the entire wall.
        view.update_map(bigger, .05, (-.20, -.10, 0.), self.pose[:2])
        new = view.summary()
        self.assertAlmostEqual(new["wall_total_m"], old["wall_total_m"])
        self.assertAlmostEqual(new["wall_seen_m"], old["wall_seen_m"])

    def test_no_short_face_or_unreachable_free_region(self):
        self.grid[:] = 0
        self.grid[10:15, 12:14] = 100
        self.assertEqual(self.views().summary()["wall_total_m"], 0.)
        self.grid[:, 25] = 100
        self.grid[12:44, 36] = 100
        view = self.views()
        self.assertTrue(all(v[0] < 1.4 for v in view.xy))

    def test_candidates_are_safe_and_ranked_by_new_length_and_grid_distance(self):
        view = self.views()
        choices = view.candidates(self.pose[:2])
        _, _, distances = reachable_geometry(self.grid, .05, self.origin, self.pose[:2], .23)
        self.assertTrue(choices)
        self.assertEqual([c.score for c in choices], sorted((c.score for c in choices), reverse=True))
        for c in choices:
            col, row = world_to_grid(c.x, c.y, .05, self.origin)
            self.assertGreaterEqual(distances[row, col], 0)
            self.assertAlmostEqual(c.score, c.expected_wall_length_m/(1+.5*c.travel_distance))
            self.assertEqual(c.kind, "wall_view")
            self.assertAlmostEqual(c.arc_rad, math.radians(40.))

    def test_rejected_pose_is_excluded_and_attempts_end(self):
        view = self.views(max_viewpoints=9, max_attempts=2)
        claimed = []
        while len(claimed) < 10:
            choices = view.candidates(self.pose[:2])
            if not choices:
                break
            c = choices[0]
            self.assertTrue(view.claim(c))
            self.assertFalse(view.claim(c))
            view.finish(c, swept=False)
            claimed.append(c)
        self.assertGreater(len(claimed), 1)
        self.assertLessEqual(len(claimed), 9)
        self.assertLessEqual(max(view.attempt_counts.values()), 2)
        self.assertFalse(view.candidates(self.pose[:2]))
        self.assertEqual(view.summary()["wall_abandoned_m"], 0.)

    def test_completed_arc_closes_only_targeted_remaining_portion(self):
        view = self.views()
        c = view.candidates(self.pose[:2])[0]
        self.assertAlmostEqual(view.remaining_gain(c), c.expected_wall_length_m)
        self.assertTrue(view.claim(c))
        view.observe((c.x, c.y, c.yaw), True)
        before = view.summary()
        view.finish(replace(c, expected_wall_length_m=0.))
        after = view.summary()
        self.assertGreater(after["wall_abandoned_m"], 0.)
        self.assertAlmostEqual(before["wall_seen_m"], after["wall_seen_m"])
        self.assertEqual(view.remaining_gain(c), 0.)

    def test_viewpoints_below_the_minimum_new_wall_are_not_offered(self):
        self.assertEqual(WallSettings().min_gain_m, .4)
        default = self.views()
        self.assertTrue(default.candidates(self.pose[:2]))
        self.assertTrue(all(c.expected_wall_length_m >= .4 - 1.e-9 for c in default.candidates(self.pose[:2])))
        # Leave only one 5 cm fragment unseen on each side of the wall.
        for threshold, offered in ((.4, False), (0., True)):
            with self.subTest(min_gain_m=threshold):
                view = self.views(min_gain_m=threshold)
                keep = {int(view.ids[i]) for i in np.flatnonzero(
                    (view.normals[:, 0] < -.9) & (np.abs(view.xy[:, 1] - 1.4) < .03))[:1]}
                self.assertEqual(len(keep), 1)
                view.seen.update(int(k) for k in view.ids if int(k) not in keep)
                self.assertEqual(bool(view.candidates(self.pose[:2])), offered)
                self.assertGreater(view.summary()["wall_remaining_m"], 0.)  # Reported, not hidden.
        with self.assertRaises(ValueError):
            WallSettings(min_gain_m=-.1)

    def test_offered_candidates_are_distinct_alternatives(self):
        def overlap(a, b):
            a, b = set(a.target_ids), set(b.target_ids)
            return len(a & b) / min(len(a), len(b))
        every = self.views(seed_spacing_m=0., max_target_overlap=1.).candidates(self.pose[:2])
        chosen = self.views().candidates(self.pose[:2])
        self.assertTrue(chosen)
        self.assertLess(len(chosen), len(every))
        # Without suppression neighbouring seeds repeat nearly the same view.
        self.assertTrue(any(overlap(a, b) > .5 for k, a in enumerate(every) for b in every[k+1:]))
        self.assertTrue(all(overlap(a, b) <= .5 + 1.e-9 for k, a in enumerate(chosen) for b in chosen[k+1:]))
        self.assertEqual([c.score for c in chosen], sorted((c.score for c in chosen), reverse=True))
        self.assertGreaterEqual(chosen[0].expected_wall_length_m, .9 * max(c.expected_wall_length_m for c in every))
        for bad in (dict(seed_spacing_m=-.1), dict(max_target_overlap=1.1), dict(max_target_overlap=-.1)):
            with self.assertRaises(ValueError):
                WallSettings(**bad)

    def test_cached_line_of_sight_is_dropped_when_the_map_changes(self):
        view = self.views()
        self.assertTrue(len(view._visible(self.pose)))
        self.assertTrue(view._los)
        blocked = self.grid.copy()
        blocked[20:37, 30] = 100  # Short occluder between the camera and the wall.
        view.update_map(blocked, self.res, self.origin, self.pose[:2])
        hits = view._visible(self.pose)
        self.assertFalse(any(view.xy[i, 0] > 1.6 for i in hits))
        self.assertEqual(view.observe(self.pose, True) > 0., bool(len(hits)))

    def test_disabled_has_no_marks_goals_or_cost(self):
        view = self.views(enabled=False)
        self.assertEqual(view.observe(self.pose, True), 0.)
        self.assertEqual(view.candidates(self.pose[:2]), [])
        self.assertEqual(view.summary()["wall_viewpoint_attempts"], 0)
