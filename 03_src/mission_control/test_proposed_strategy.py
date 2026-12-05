"""Offline policy and real state-machine handoff tests."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    from .state_machine import ActionKind as A, Config, EventKind as E, Phase, State
    from .strategies import AlternativeResult, Decision, Goal, ProposedStrategy, ReassessmentContext
    from .test_state_machine import Harness
except ImportError:
    from state_machine import ActionKind as A, Config, EventKind as E, Phase, State
    from strategies import AlternativeResult, Decision, Goal, ProposedStrategy, ReassessmentContext
    from test_state_machine import Harness


def frontier(goal_id, gain=.5, kind="frontier", opportunistic=False):
    return Goal(goal_id, SimpleNamespace(kind=kind, expected_gain_m2=gain,
                                         opportunistic=opportunistic))


class ProposedPolicyTests(unittest.TestCase):
    def setUp(self):
        # Distance guard off: these goals carry no position; the guard has its own tests.
        self.policy = ProposedStrategy(threshold_m2=.25, result_ttl_s=3., max_map_lag=3, max_switches=2,
                                       min_goal_distance_m=0.)
        self.old = frontier("old")
        self.new = frontier("new", gain=.25)
        self.result = AlternativeResult("old", 5, 10, 8., .24, self.new)

    def context(self, **data):
        tick = dict(alternative=self.result, map_seq=10, nav_token=5)
        tick.update(data)
        return ReassessmentContext(10., self.old, 0., tick)

    def assert_hold(self, context, reason):
        self.assertEqual(self.policy.rejection_reason(context), reason)
        self.assertEqual(self.policy.reassess(context), Decision.hold())

    def test_high_and_invalid_snapshot_values_hold_even_when_live_gain_is_low(self):
        for gain, reason in ((.25, "current_gain_at_or_above_threshold"),
                             (1., "current_gain_at_or_above_threshold"),
                             (None, "invalid_current_gain"), (float("nan"), "invalid_current_gain"),
                             (float("inf"), "invalid_current_gain"), (-.1, "invalid_current_gain")):
            with self.subTest(gain=gain):
                result = replace(self.result, current_gain_m2=gain)
                self.assert_hold(self.context(alternative=result, current_gain_m2=.01), reason)

    def test_missing_low_value_and_nonfrontier_replacements_hold(self):
        for candidate, reason in ((None, "no_alternative"), (frontier("low", .24), "alternative_below_threshold"),
                                  (frontier("bad", float("nan")), "alternative_below_threshold"),
                                  (frontier("clean", kind="cleanup"), "alternative_not_frontier"),
                                  (self.old, "same_goal")):
            with self.subTest(candidate=candidate):
                self.assert_hold(self.context(alternative=replace(self.result, replacement=candidate)), reason)
        self.assert_hold(self.context(alternative=None), "no_alternative")

    def test_goal_and_token_must_match(self):
        self.assert_hold(self.context(alternative=replace(self.result, goal_id="retired")), "goal_changed")
        self.assert_hold(self.context(nav_token=6), "nav_token_changed")

    def test_snapshot_lag_and_expiry_independently_invalidate_result(self):
        self.assert_hold(self.context(map_seq=14), "map_lag")
        self.assert_hold(self.context(map_seq=9), "invalid_map_seq")
        self.assert_hold(self.context(alternative=replace(self.result, produced_at=6.99)), "expired")
        self.assert_hold(self.context(alternative=replace(self.result, produced_at=10.1)), "expired")

    def test_lagged_snapshot_can_switch_at_threshold_and_ttl_boundary(self):
        for lag in (0, 1, 2, 3):
            with self.subTest(lag=lag):
                context = self.context(map_seq=10+lag, current_gain_m2=10.,
                                       alternative=replace(self.result, produced_at=7.))
                self.assertEqual(self.policy.reassess(context), Decision.switch(self.new))
                self.assertEqual(self.policy.reassess(context), Decision.switch(self.new))

    def test_cleanup_opportunistic_revisit_and_wall_always_hold(self):
        for kind, opportunistic in (("cleanup", False), ("cleanup", True), ("revisit", False), ("wall_view", False)):
            with self.subTest(kind=kind, opportunistic=opportunistic):
                goal = frontier("old", kind=kind, opportunistic=opportunistic)
                self.assert_hold(replace(self.context(), goal=goal), "not_frontier")

    def test_switched_goal_and_run_limit_each_prevent_switch(self):
        self.assert_hold(replace(self.context(), goal_from_switch=True), "goal_from_switch")
        self.assert_hold(replace(self.context(), effective_switches=2), "switch_limit")

    def test_invalid_configuration_is_rejected(self):
        for kwargs in (dict(threshold_m2=float("nan")), dict(result_ttl_s=0.),
                       dict(max_map_lag=-1), dict(max_switches=1.5), dict(min_goal_distance_m=-.1),
                       dict(min_goal_distance_m=float("nan")), dict(min_goal_distance_m=float("inf"))):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ProposedStrategy(**kwargs)


class ProposedMachineTests(unittest.TestCase):
    def navigation(self, *, max_switches=3, config=None):
        # Distance guard off: these TICKs carry no robot pose; see ProposedDistanceGuardTests.
        h = Harness(strategy=ProposedStrategy(max_switches=max_switches, min_goal_distance_m=0.), config=config)
        h.navigate(frontier("initial"))
        return h

    def assessment(self, h, at=None, new_id="alternative", token=None):
        at = h.m.goal_started_at + h.m.config.minimum_hold_s + .01 if at is None else at
        nav_token = h.m.nav_token if token is None else token
        result = AlternativeResult(h.m.goal.goal_id, nav_token, 21, at, .01, frontier(new_id))
        return h.send(E.TICK, at=at, alternative=result, map_seq=22, nav_token=nav_token)

    def applied_switch(self, h):
        self.assessment(h)
        step = h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(step.records[-1].reason, "strategy_switch_applied")
        self.assertEqual(h.action(A.SEND_NAV).data["goal"].goal_id, "alternative")

    def test_hold_then_cancel_barrier_and_fresh_navigation_token(self):
        h = self.navigation()
        old_token, start = h.m.nav_token, h.m.goal_started_at
        with patch.object(ProposedStrategy, "reassess", wraps=h.m.strategy.reassess) as policy:
            self.assessment(h, start+4.99)
            policy.assert_not_called()
            step = self.assessment(h)
            policy.assert_called_once()
        self.assertEqual(step.records[-1].reason, "strategy_requested_switch")
        self.assertNotIn(A.SEND_NAV, [a.kind for a in step.actions])
        self.assertEqual(h.m.phase, Phase.WAIT_CANCEL)
        self.assertEqual(h.m.effective_switches, 0)
        cancel = h.m.cancel_token
        h.send(E.CANCEL_ACK, cancel+1)
        self.assertEqual(h.m.nav_token, old_token)
        self.assertEqual(h.m.effective_switches, 0)
        step = h.send(E.CANCEL_ACK, cancel)
        self.assertEqual(step.records[-1].reason, "strategy_switch_applied")
        self.assertEqual(h.action(A.SEND_NAV).token, h.m.nav_token)
        self.assertNotEqual(h.m.nav_token, old_token)
        self.assertEqual(h.m.goal_started_at, h.at)
        self.assertTrue(h.m.goal_from_switch)
        h.send(E.CANCEL_ACK, cancel)
        self.assertEqual(h.m.effective_switches, 1)

    def test_confirm_sweep_recovery_and_selection_do_not_evaluate_policy(self):
        for target in (State.CONFIRM, State.VIEWPOINT_SWEEP, State.HALT_RECOVER, Phase.SELECTING):
            with self.subTest(target=target):
                h = self.navigation()
                if target == State.CONFIRM:
                    h.confirm()
                elif target == State.HALT_RECOVER:
                    h.send(E.SENSOR_STALE)
                else:
                    h.send(E.NAV_ARRIVED, h.m.nav_token)
                    if target == Phase.SELECTING:
                        h.send(E.SWEEP_DONE, h.m.operation_token)
                with patch.object(ProposedStrategy, "reassess", wraps=h.m.strategy.reassess) as policy:
                    h.send(E.TICK, at=6.)
                    policy.assert_not_called()

    def test_cancel_failure_or_timeout_recovers_original_and_can_switch_again(self):
        for outcome in (E.CANCEL_FAILED, E.TICK, E.SENSOR_STALE):
            with self.subTest(outcome=outcome):
                h = self.navigation()
                self.assessment(h)
                if outcome == E.TICK:
                    h.send(outcome, at=h.m.cancel_deadline)
                elif outcome == E.CANCEL_FAILED:
                    h.send(outcome, h.m.cancel_token)
                else:
                    h.send(outcome)
                self.assertEqual(h.m.state, State.HALT_RECOVER)
                self.assertEqual(h.m.effective_switches, 0)
                self.assertEqual(h.m.saved_goal.goal_id, "initial")
                h.recovered()
                self.assertEqual(h.action(A.VALIDATE_GOAL).data["goal"].goal_id, "initial")
                h.resume()
                self.assertEqual(h.m.goal.goal_id, "initial")
                self.assertFalse(h.m.goal_from_switch)
                self.applied_switch(h)
                self.assertEqual(h.m.effective_switches, 1)

    def test_confirmation_resumes_switched_goal_protected_from_another_switch(self):
        h = self.navigation()
        self.applied_switch(h)
        switched_nav = h.m.nav_token
        confirm = h.confirm()
        h.send(E.CONFIRM_SUCCEEDED, confirm)
        registration = h.action(A.SUBMIT_REGISTRATION)
        self.assertEqual(h.action(A.VALIDATE_GOAL).data["goal"].goal_id, "alternative")
        h.send(E.REGISTRATION_RESULT, registration.token, accepted=True)
        h.resume()
        self.assertNotEqual(h.m.nav_token, switched_nav)
        self.assertTrue(h.m.goal_from_switch)
        step = self.assessment(h, new_id="third")
        self.assertEqual(step.records[-1].reason, "strategy_hold")
        self.assertEqual(h.m.goal.goal_id, "alternative")
        self.assertEqual(h.m.effective_switches, 1)

    def test_sensor_recovery_after_effective_switch_validates_current_goal(self):
        h = self.navigation()
        self.applied_switch(h)
        h.send(E.SENSOR_STALE)
        h.recovered()
        self.assertEqual(h.action(A.VALIDATE_GOAL).data["goal"].goal_id, "alternative")
        h.send(E.GOAL_VALIDATED, h.m.validation_token, valid=True)
        self.assertEqual(h.m.goal.goal_id, "alternative")
        self.assertTrue(h.m.goal_from_switch)

    def test_finish_or_timeout_ends_protection_and_cap_still_applies(self):
        for outcome in (E.NAV_FAILED, E.NAV_TIMEOUT, E.NAV_ARRIVED):
            with self.subTest(outcome=outcome):
                h = self.navigation(max_switches=1)
                self.applied_switch(h)
                h.send(outcome, h.m.nav_token)
                self.assertFalse(h.m.goal_from_switch)
                if outcome == E.NAV_ARRIVED:
                    h.send(E.SWEEP_DONE, h.m.operation_token)
                elif outcome == E.NAV_TIMEOUT:
                    h.send(E.CANCEL_ACK, h.m.cancel_token)
                h.navigate(frontier("alternative"))
                self.assertFalse(h.m.goal_from_switch)
                self.assertEqual(self.assessment(h, new_id="third").records[-1].reason, "strategy_hold")
                self.assertEqual(h.m.effective_switches, 1)

    def test_stale_tick_cannot_supply_its_own_authoritative_token(self):
        h = self.navigation()
        self.assertEqual(self.assessment(h, token=h.m.nav_token+1).records[-1].reason, "strategy_hold")

    def test_switch_does_not_refresh_stagnation_deadline(self):
        h = self.navigation(config=Config(stagnation_timeout_s=8.))
        last_progress = h.m.last_progress
        self.applied_switch(h)
        h.send(E.TICK, at=last_progress+8.)
        self.assertEqual(h.action(A.SAVE_RESULT).data["reason"], "persistent_stagnation")
        self.assertEqual(h.m.effective_switches, 1)


class ProposedDistanceGuardTests(unittest.TestCase):
    """Default guard: no switch while the robot is within 2 m of its goal."""
    def setUp(self):
        self.policy = ProposedStrategy()
        self.old = Goal("old", SimpleNamespace(kind="frontier", expected_gain_m2=.5, x=3., y=4.))
        self.new = frontier("new", gain=.5)
        self.result = AlternativeResult("old", 5, 10, 8., .1, self.new)

    def context(self, robot_pose):
        return ReassessmentContext(10., self.old, 0., dict(alternative=self.result, map_seq=10,
                                                           nav_token=5, robot_pose=robot_pose))

    def test_default_guard_holds_within_two_metres_and_without_a_pose(self):
        self.assertEqual(self.policy.min_goal_distance_m, 2.)
        for pose, reason in (((3., 2.01, 0.), "near_goal"), ((3., 4., 0.), "near_goal"),
                             (None, "robot_pose_unavailable"), ((float("nan"), 0., 0.), "robot_pose_unavailable"),
                             ((1.,), "robot_pose_unavailable")):
            with self.subTest(pose=pose):
                self.assertEqual(self.policy.rejection_reason(self.context(pose)), reason)
                self.assertEqual(self.policy.reassess(self.context(pose)), Decision.hold())
        far = self.context((3., 2., 0.))  # Exactly 2 m away: allowed.
        self.assertIsNone(self.policy.rejection_reason(far))
        self.assertEqual(self.policy.reassess(far), Decision.switch(self.new))

    def test_zero_disables_the_guard(self):
        off = ProposedStrategy(min_goal_distance_m=0.)
        self.assertEqual(off.reassess(self.context(None)), Decision.switch(self.new))
        self.assertEqual(off.reassess(self.context((3., 4., 0.))), Decision.switch(self.new))

    def test_machine_holds_near_goal_then_switches_once_far(self):
        h = Harness(strategy=ProposedStrategy())
        h.navigate(Goal("initial", SimpleNamespace(kind="frontier", expected_gain_m2=.5, x=3., y=4.)))
        at = h.m.goal_started_at + h.m.config.minimum_hold_s + .01
        result = AlternativeResult("initial", h.m.nav_token, 21, at, .01, frontier("alternative"))
        step = h.send(E.TICK, at=at, alternative=result, map_seq=22, nav_token=h.m.nav_token,
                      robot_pose=(3., 3., 0.))
        self.assertEqual(step.records[-1].reason, "strategy_hold")
        self.assertIsNone(h.m.cancel_token)
        step = h.send(E.TICK, at=at+1., alternative=result, map_seq=22, nav_token=h.m.nav_token,
                      robot_pose=(0., 0., 0.))
        self.assertEqual(step.records[-1].reason, "strategy_requested_switch")
