"""Deterministic scheduling of the real worker and selector, without a ROS graph."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from g13_frontiers.frontier_core import Candidate, reachable_geometry, world_to_grid
from g13_frontiers.frontier_selector import FrontierSelector, visible_unknown_area
from g13_mission.proposed import ProposedReassessment
from g13_mission_logic.state_machine import Config, Event, EventKind as E, MissionMachine, Phase, State
from g13_mission_logic.strategies import Goal, ProposedStrategy


class ProposedNodeTests(unittest.TestCase):
    def setUp(self):
        # Distance guard off: the robot below is 1.4 m from the goal; the guard has its own test.
        self.policy = ProposedStrategy(min_goal_distance_m=0.)
        # A known room bordered by unknown space; the old viewpoint in its
        # middle sees no unknown. Other safe viewpoints can see its boundary.
        grid = np.full((100, 100), -1)
        grid[20:80, 20:80] = 0
        self.snapshot = (grid, .1, (0., 0., 0.))
        self.old = Goal("frontier_1", Candidate(5., 5., 0., 10, 1., 1.))
        self.logs, self.jobs = [], []
        self.m = MissionMachine(["exit"], Config(), self.policy)
        self.m.dispatch(Event(E.SYSTEM_READY, 0.))
        self.m.dispatch(Event(E.SWEEP_DONE, .1, self.m.operation_token))
        self.m.dispatch(Event(E.GOAL_SELECTED, .2, self.m.selection_token, {"goal": self.old}))
        self.n = SimpleNamespace(machine=self.m, grid=self.snapshot, selector=FrontierSelector(),
            current_gain=.1, gain_key=(12, self.old.goal_id, self.m.nav_token, None),
            robot_xy=(4., 4.), robot_pose=(4., 4., 0.), map_seq=12, last_now=5.2,
            output=SimpleNamespace(log=lambda stream, row: self.logs.append(row)),
            submit=lambda fn, args, done: self.jobs.append((fn, args, done)),
            plan=Mock(side_effect=AssertionError("planner called during navigation")))
        self.n.now = lambda: self.n.last_now
        self.adapter = ProposedReassessment(self.n, self.policy, 5.)

    def tick(self, t):
        self.n.last_now = t
        data = self.adapter.tick_data(t)
        self.adapter.schedule(t)
        return data

    def complete(self):
        fn, args, done = self.jobs.pop()
        done(fn(*args))

    def test_job_gates_identity_kind_state_hold_and_value(self):
        self.tick(5.19)
        for kind, opportunistic in (("wall_view", False), ("revisit", False), ("cleanup", False), ("cleanup", True)):
            self.m.goal = Goal("frontier_1", replace(self.old.data, kind=kind, opportunistic=opportunistic))
            self.tick(5.2)
        self.m.goal = self.old
        for state, phase in ((State.CONFIRM, None), (State.VIEWPOINT_SWEEP, None),
                             (State.HALT_RECOVER, None), (State.EXPLORE, Phase.SELECTING)):
            self.m.state, self.m.phase = state, phase
            self.tick(5.2)
        self.m.state, self.m.phase = State.EXPLORE, Phase.NAVIGATING
        self.m.cancel_token = 80
        self.tick(5.2)
        self.m.cancel_token = None
        for value in (None, self.policy.threshold_m2, 1., float("nan"), float("inf"), -1.):
            self.n.current_gain = value
            self.tick(5.2)
        self.n.current_gain = 0.
        self.n.gain_key = (12, "wrong", self.m.nav_token, None)
        self.tick(5.2)
        self.assertFalse(self.jobs)
        self.n.gain_key = (12, self.old.goal_id, self.m.nav_token, None)
        self.tick(5.2)
        self.tick(5.4)
        self.assertEqual(len(self.jobs), 1)
        self.assertEqual(self.adapter.throttled["worker_busy"], 1)

    def test_no_candidate_retries_only_after_interval_and_another_map(self):
        self.n.selector.select = Mock(return_value=([], {}))
        self.tick(5.2)
        self.n.map_seq += 1
        self.n.last_now = 6.
        self.complete()
        self.assertEqual(self.logs[-1]["reason"], "no_eligible_frontier")
        self.tick(10.99)
        self.tick(11.)
        self.assertFalse(self.jobs)
        self.n.map_seq += 1
        self.tick(11.2)
        self.assertEqual(len(self.jobs), 1)
        summary = self.adapter.summary()
        self.assertEqual(summary["proposed_alternatives_by_outcome"], {"not_found": 1})
        self.assertEqual(summary["proposed_throttled_by_reason"], {"retry_interval": 1, "map_not_advanced": 1})
        self.assertEqual((summary["proposed_no_switch"], summary["proposed_throttled"]), (1, 2))

    def test_value_recomputed_before_selector_on_snapshot(self):
        self.n.grid = (np.full((100, 100), -1), *self.snapshot[1:])
        self.n.selector.select = Mock()
        self.tick(5.2)  # Cached value is low, but this snapshot sees unknown.
        self.complete()
        self.n.selector.select.assert_not_called()
        self.assertEqual(self.logs[-1]["reason"], "current_gain_at_or_above_threshold")
        self.n.map_seq += 1
        self.tick(6.)
        self.assertFalse(self.jobs)

    def test_one_grid_for_both_values_and_reachable_route_even_two_maps_later(self):
        self.tick(5.2)
        self.n.grid = (np.full((100, 100), -1), *self.snapshot[1:])
        self.n.map_seq += 2
        self.n.last_now = 6.
        self.complete()
        data = self.tick(6.2)
        result = data["alternative"]
        self.assertEqual((result.map_seq, data["map_seq"]), (12, 14))
        self.assertEqual(result.current_gain_m2, 0.)
        candidate = result.replacement.data
        self.assertAlmostEqual(candidate.expected_gain_m2, visible_unknown_area(*self.snapshot,
            (candidate.x, candidate.y), self.n.selector.settings.gain_radius))
        _, _, distances = reachable_geometry(*self.snapshot, self.n.robot_xy, self.n.selector.settings.clearance)
        col, row = world_to_grid(candidate.x, candidate.y, *self.snapshot[1:])
        self.assertGreaterEqual(distances[row, col], 0)
        self.assertAlmostEqual(candidate.travel_distance, distances[row, col]*self.snapshot[1])
        self.n.plan.assert_not_called()
        step = self.m.dispatch(Event(E.TICK, 6.2, data=data))
        self.adapter.observe(step, 6.2)
        self.assertFalse(self.adapter.throttled)
        self.assertEqual(self.logs[-1]["event"], "proposed_switch_requested")
        self.assertEqual(self.logs[-1]["used_map_lag"], 2)
        self.n.map_seq = 16  # Freshness is checked on use, not again after ACK.
        step = self.m.dispatch(Event(E.CANCEL_ACK, 7.5, self.m.cancel_token))
        self.adapter.observe(step, 7.5)
        row = self.logs[-1]
        self.assertEqual((row["outcome"], row["old_goal"], row["new_goal"]), ("switched", self.old, result.replacement))
        self.assertEqual((row["used_map_lag"], row["map_lag"], row["score"]), (2, 4, candidate.score))
        self.assertEqual(row["reachability"], "safe_grid_connectivity")

    def test_lag_and_result_age_are_independent_even_with_delayed_callback(self):
        self.tick(5.2)
        self.n.map_seq += 4
        self.complete()
        self.assertEqual((self.logs[-1]["reason"], self.logs[-1]["map_lag"]), ("map_lag", 4))
        self.tick(6.)
        fn, args, done = self.jobs.pop()
        reply = fn(*args)
        self.n.last_now = 10.
        done(reply)
        self.assertEqual(self.logs[-1]["reason"], "expired")
        self.assertEqual(self.logs[-1]["produced_at"], 6.)

    def test_running_job_remains_single_across_token_change_and_late_result_is_discarded(self):
        self.tick(5.2)
        self.m.nav_token += 1
        self.n.gain_key = (12, self.old.goal_id, self.m.nav_token, None)
        self.tick(5.4)
        self.assertEqual(len(self.jobs), 1)
        self.complete()
        self.assertEqual(self.logs[-1]["reason"], "nav_token_changed")
        self.assertNotIn("alternative", self.tick(6.))
        self.assertEqual(len(self.jobs), 1)
        self.m.goal = Goal("another_id", self.old.data)
        self.complete()
        self.assertEqual(self.logs[-1]["reason"], "goal_changed")

    def test_cached_result_discarded_on_confirmation_or_delayed_use(self):
        self.tick(5.2)
        self.complete()
        self.m.dispatch(Event(E.CANDIDATE, 5.3, data={"target_id": "exit"}))
        self.assertNotIn("alternative", self.tick(5.4))
        self.assertEqual(self.logs[-1]["reason"], "navigation_interrupted")
        self.assertIsNone(self.adapter.attempt)

    def test_selection_filters_cleanup_neighbours_threshold_and_retains_shared_score_order(self):
        base = self.old.data
        ranked = [replace(base, x=8., kind="cleanup", opportunistic=True, expected_gain_m2=2., score=10.),
                  replace(base, x=5.2, expected_gain_m2=2., score=9.),
                  replace(base, x=7.5, expected_gain_m2=.2, score=8.),
                  replace(base, x=7., expected_gain_m2=.25, score=3.),
                  replace(base, x=8., expected_gain_m2=1., score=2.)]
        self.n.selector.select = Mock(return_value=(ranked, {}))
        self.tick(5.2)
        self.n.selector.select.assert_not_called()  # Only the submitted task calls select().
        self.complete()
        self.assertEqual(self.tick(5.4)["alternative"].replacement.data, ranked[3])
        self.n.plan.assert_not_called()

    def test_cooldown_filtered_by_shared_selector_when_choosing_an_alternative(self):
        selector = self.n.selector
        ranked, _ = selector.select(*self.snapshot, self.n.robot_xy, 1.)
        selector.defer(ranked[0], 2.)
        expected, _ = selector.select(*self.snapshot, self.n.robot_xy, 4.)
        self.assertNotIn(ranked[0], expected)
        self.tick(5.2)
        self.complete()
        self.assertEqual(self.tick(5.4)["alternative"].replacement.data, expected[0])
        self.assertFalse(selector.visits)

    def test_cancel_failure_logs_one_discard_and_no_applied_switch(self):
        self.tick(5.2)
        self.complete()
        step = self.m.dispatch(Event(E.TICK, 5.4, data=self.tick(5.4)))
        self.adapter.observe(step, 5.4)
        step = self.m.dispatch(Event(E.CANCEL_FAILED, 5.6, self.m.cancel_token))
        self.adapter.observe(step, 5.6)
        self.assertEqual((self.logs[-1]["outcome"], self.logs[-1]["reason"]), ("discarded", "cancel_not_acknowledged"))
        self.assertEqual(self.adapter.summary()["proposed_alternatives_by_outcome"], {"discarded": 1})
        self.assertEqual(self.m.effective_switches, 0)

    def test_distance_guard_blocks_work_near_goal_and_discards_a_cached_result(self):
        guarded = ProposedStrategy()  # Default 2 m guard; the goal is at (5, 5).
        self.m.strategy = guarded
        self.adapter = ProposedReassessment(self.n, guarded, 5.)
        self.tick(5.2)  # Robot (4, 4) is 1.41 m away: no worker job.
        self.assertFalse(self.jobs)
        self.n.robot_xy, self.n.robot_pose = (2.5, 2.5), (2.5, 2.5, 0.)  # 3.54 m away.
        self.tick(5.4)
        self.assertEqual(len(self.jobs), 1)
        self.complete()
        self.assertIn("alternative", self.tick(5.6))
        self.n.robot_xy, self.n.robot_pose = (4.2, 4.2), (4.2, 4.2, 0.)  # Inside 2 m before use.
        self.assertNotIn("alternative", self.tick(5.8))
        self.assertEqual((self.logs[-1]["outcome"], self.logs[-1]["reason"]), ("discarded", "near_goal"))
        self.assertFalse(self.jobs)
