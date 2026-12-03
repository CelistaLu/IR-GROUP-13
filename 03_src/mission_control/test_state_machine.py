"""Synthetic-event tests only: no ROS, truth, real time, sleeps or robot I/O."""
from dataclasses import dataclass, replace
from types import SimpleNamespace
import unittest

try:
    from .state_machine import (ActionKind as A, Config, Event, EventKind as E,
                                MissionMachine, Phase, State)
    from .strategies import BaselineStrategy, Decision, Goal, ReassessmentContext
    from .sign_motion import SignAttempts
except ImportError:
    from state_machine import (ActionKind as A, Config, Event, EventKind as E,
                               MissionMachine, Phase, State)
    from strategies import BaselineStrategy, Decision, Goal, ReassessmentContext
    from sign_motion import SignAttempts


class FakeStrategy:
    def __init__(self, replacement=None):
        self.replacement = replacement
        self.calls = []

    def reassess(self, context):
        self.calls.append(context)
        return Decision.switch(self.replacement) if self.replacement else Decision.hold()


class Harness:
    def __init__(self, **kwargs):
        self.m = MissionMachine(kwargs.pop("required_ids", ["A", "B"]), **kwargs)
        self.at = self.m.now
        self.last = None

    def send(self, kind, token=None, at=None, **data):
        self.at = self.at + .1 if at is None else at
        self.last = self.m.dispatch(Event(kind, self.at, token, data))
        return self.last

    def action(self, kind):
        return next(a for a in self.last.actions if a.kind == kind)

    def select_after_start(self):
        self.send(E.SYSTEM_READY)
        self.send(E.SWEEP_DONE, self.m.operation_token, at=self.at)

    def navigate(self, goal=None):
        if self.m.state == State.INIT:
            self.select_after_start()
        goal = goal or Goal("P", {"x": 1., "y": 2.})
        self.send(E.GOAL_SELECTED, self.m.selection_token, goal=goal)
        return self.m.nav_token

    def confirm(self, target="A"):
        self.send(E.CANDIDATE, target_id=target)
        self.send(E.CANCEL_ACK, self.m.cancel_token)
        return self.m.operation_token

    def recovered(self):
        self.send(E.CANCEL_ACK, self.m.cancel_token)
        return self.send(E.SENSOR_RECOVERED)

    def resume(self, valid=True):
        if self.m.saved_goal is None:
            return self.send(E.TICK)
        return self.send(E.GOAL_VALIDATED, self.m.validation_token, valid=valid)


class MissionTests(unittest.TestCase):
    sign = dict(target_id="A", class_label="VALVE", position=(1.5, .1, .5),
                robot_pose=(0., 0., 0.))

    def assertAction(self, result, kind):
        self.assertIn(kind, [a.kind for a in result.actions])

    def assertTerminal(self, result, reason, completed=False):
        self.assertEqual(result.state, State.COMPLETED if completed else State.TERMINATED)
        self.assertAction(result, A.STOP)
        save = next(a for a in result.actions if a.kind == A.SAVE_RESULT)
        self.assertEqual(save.data["reason"], reason)
        self.assertEqual(save.data["completed"], completed)

    def test_normal_explore_sweep_confirm_register_complete(self):
        h = Harness()
        nav = h.navigate()
        self.assertEqual(h.m.phase, Phase.NAVIGATING)
        h.send(E.NAV_ARRIVED, nav)
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        h.send(E.SWEEP_DONE, h.m.operation_token)
        self.assertEqual(h.m.phase, Phase.SELECTING)
        h.navigate(Goal("Q"))
        for target in ("A", "B"):
            h.confirm(target)
            h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, evidence={"map_xy": (1, 2)})
            registration = h.action(A.SUBMIT_REGISTRATION)
            self.assertEqual(h.m.state, State.RESUME)
            self.assertNotIn(target, h.m.registered_ids)
            result = h.send(E.REGISTRATION_RESULT, registration.token, accepted=True)
            if target == "A":
                h.resume()
            else:
                self.assertTerminal(result, "all_required_ids_registered", completed=True)

    def test_first_goal_waits_for_full_startup_sweep(self):
        h = Harness()
        result = h.send(E.SYSTEM_READY)
        self.assertIsNone(h.action(A.START_SWEEP).data["goal"])
        self.assertNotIn(A.SELECT_GOAL, [a.kind for a in result.actions])
        self.assertAlmostEqual(h.m.operation_deadline - h.at, 20.)
        self.assertAction(h.send(E.SWEEP_DONE, h.m.operation_token), A.SELECT_GOAL)

    def test_startup_sweep_restarts_after_failed_or_successful_confirmation(self):
        for outcome in (E.CONFIRM_FAILED, E.CONFIRM_SUCCEEDED):
            with self.subTest(outcome=outcome):
                h = Harness()
                h.send(E.SYSTEM_READY)
                old = h.m.operation_token
                h.confirm()
                result = h.send(outcome, h.m.operation_token)
                self.assertAction(result, A.START_SWEEP)
                self.assertIsNone(h.action(A.START_SWEEP).data["goal"])
                self.assertNotEqual(old, h.m.operation_token)
                self.assertNotIn(A.SELECT_GOAL, [a.kind for a in result.actions])

    def test_startup_sweep_failure_or_timeout_uses_no_recovery(self):
        for timeout in (False, True):
            with self.subTest(timeout=timeout):
                h = Harness()
                h.send(E.SYSTEM_READY)
                if timeout:
                    self.assertAction(h.send(E.TICK, at=h.m.operation_deadline), A.CANCEL_NAV)
                    result = h.send(E.CANCEL_ACK, h.m.cancel_token)
                else:
                    result = h.send(E.SWEEP_FAILED, h.m.operation_token)
                self.assertAction(result, A.SELECT_GOAL)
                self.assertEqual(h.m.recovery_count, 0)

    def turning(self, h):
        h.navigate()
        h.send(E.CANDIDATE, **self.sign)
        action = h.send(E.CANCEL_ACK, h.m.cancel_token).actions[-1]
        self.assertEqual((action.kind, action.data["mode"]), (A.START_TURN, "align"))
        self.assertEqual(action.data["position"], self.sign["position"])
        return action.token

    def test_turn_waits_for_new_stop_then_gives_full_confirmation_window(self):
        h = Harness()
        turn = self.turning(h)
        self.assertFalse(h.send(E.TURN_DONE, turn + 1).actions)
        self.assertFalse(h.send(E.TURN_DONE).actions)
        result = h.send(E.TURN_DONE, turn, at=h.at + 5.)
        self.assertAction(result, A.CANCEL_NAV)
        self.assertNotIn(A.START_CONFIRM, [a.kind for a in result.actions])
        self.assertEqual(h.m.candidate, "A")
        self.assertFalse(h.send(E.TURN_FAILED, turn).actions)
        h.send(E.CANCEL_ACK, h.m.cancel_token, at=h.at + 1.)
        self.assertEqual(h.action(A.START_CONFIRM).data["deadline"], h.at + 10.)

    def test_turn_refused_or_timeout_confirms_after_stop_with_no_recovery(self):
        for timeout in (False, True):
            with self.subTest(timeout=timeout):
                h = Harness()
                turn = self.turning(h)
                result = h.send(E.TICK, at=h.m.operation_deadline) if timeout else h.send(E.TURN_FAILED, turn)
                self.assertAction(result, A.CANCEL_NAV)
                self.assertFalse(h.send(E.TURN_DONE, turn).actions)
                self.assertAction(h.send(E.CANCEL_ACK, h.m.cancel_token), A.START_CONFIRM)
                self.assertEqual(h.m.recovery_count, 0)

    def test_turn_unconfirmed_stop_enters_recovery(self):
        h = Harness()
        turn = self.turning(h)
        h.send(E.TURN_DONE, turn)
        self.assertEqual(h.send(E.CANCEL_FAILED, h.m.cancel_token).state, State.HALT_RECOVER)
        self.assertEqual(h.m.recovery_count, 1)

    def test_offset_retry_at_most_once_and_unavailable_view_skips_retry(self):
        for can_fit in (False, True):
            with self.subTest(can_fit=can_fit):
                h = Harness()
                turn = self.turning(h)
                h.send(E.TURN_SKIPPED, turn)
                h.send(E.CONFIRM_FAILED, h.m.operation_token)
                self.assertEqual(h.action(A.START_TURN).data["mode"], "retry")
                self.assertEqual(h.m.candidate, "A")
                if can_fit:
                    h.send(E.TURN_DONE, h.m.operation_token)
                    h.send(E.CANCEL_ACK, h.m.cancel_token)
                    self.assertEqual(h.action(A.START_CONFIRM).data["attempt"], 2)
                    result = h.send(E.CONFIRM_FAILED, h.m.operation_token)
                else:
                    result = h.send(E.TURN_SKIPPED, h.m.operation_token)
                self.assertEqual(result.state, State.RESUME)
                self.assertNotIn(A.START_TURN, [a.kind for a in result.actions])
                self.assertIsNone(h.m.candidate)

    def test_active_revisit_bypasses_translation_and_turns_before_confirm(self):
        h = Harness(config=replace(Config(), confirmation_retries=0))
        h.send(E.SYSTEM_READY)
        h.send(E.CANDIDATE, **self.sign)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        h.send(E.SWEEP_DONE, h.m.operation_token)
        item = h.m.attempts.next_revisit()
        self.assertEqual(item.attempts, 1)
        self.assertIsNone(h.m.attempts.next_revisit())
        nav = h.navigate(Goal("visit", SimpleNamespace(kind="revisit")))
        h.send(E.NAV_ARRIVED, nav, **self.sign)
        self.assertEqual(h.action(A.CANCEL_NAV).token, h.m.cancel_token)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.action(A.START_TURN).data["mode"], "align")
        h.send(E.TURN_DONE, h.m.operation_token)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.action(A.START_CONFIRM).data["attempt"], 2)
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token)
        h.send(E.REGISTRATION_RESULT, h.action(A.SUBMIT_REGISTRATION).token, accepted=True)
        self.assertFalse(h.m.attempts.entries)
        self.assertIsNone(h.m.saved_goal)

    def test_revisit_arrival_without_live_slot_reselects_and_never_confirms_none_id(self):
        # The node omits target_id when no slot can be claimed. A legacy None
        # ID in required_ids must not be mistaken for that missing slot.
        h = Harness(required_ids=["A", None])
        nav = h.navigate(Goal("visit", SimpleNamespace(kind="revisit")))
        result = h.send(E.NAV_ARRIVED, nav, position=(1.5, .1, .5), class_label="VALVE",
                        robot_pose=(0., 0., 0.))
        self.assertEqual(result.records[-1].reason, "revisit_slot_unavailable")
        self.assertAction(result, A.SELECT_GOAL)
        self.assertNotIn(A.CANCEL_NAV, [a.kind for a in result.actions])
        self.assertIsNone(h.m.candidate)

    def test_more_candidates_never_consumes_no_goal_rechecks(self):
        h = Harness(config=replace(Config(), no_goal_rechecks=0, stagnation_timeout_s=5.))
        h.select_after_start()
        for _ in range(7):
            self.assertAction(h.send(E.SELECT_MORE, h.m.selection_token), A.SELECT_GOAL)
        self.assertEqual(h.m.no_goal_count, 0)
        self.assertTerminal(h.send(E.NO_GOAL, h.m.selection_token), "exploration_exhausted_incomplete")
        h = Harness(config=replace(Config(), stagnation_timeout_s=5.))
        h.select_after_start()
        batch = [Event(E.SELECT_MORE, h.at+5., h.m.selection_token), Event(E.TICK, h.at+5.)]
        self.assertTerminal(h.m.dispatch_many(batch), "persistent_stagnation")

    def arrive_wall(self, h, wall):
        """Arrive, accept the planned start heading as already correct, and start the arc."""
        h.send(E.NAV_ARRIVED, h.navigate(wall))
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        self.assertEqual(h.action(A.START_SWEEP).data["goal"], wall)

    def test_first_wall_arrival_restores_start_heading_before_the_arc(self):
        h = Harness()
        wall = Goal("wall", SimpleNamespace(kind="wall_view", yaw=.24))
        result = h.send(E.NAV_ARRIVED, h.navigate(wall))
        self.assertEqual(h.m.state, State.TURNING)
        self.assertEqual(h.action(A.START_TURN).data["mode"], "wall_start")
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
        result = h.send(E.TURN_DONE, h.m.operation_token)
        self.assertAction(result, A.CANCEL_NAV)  # Verified stop before the arc.
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.action(A.START_SWEEP).data["goal"], wall)
        self.assertFalse(h.m.sweep_interrupted)
        self.assertEqual(h.m.recovery_count, 0)

    def test_first_ordinary_arrival_still_sweeps_without_a_turn(self):
        h = Harness()
        result = h.send(E.NAV_ARRIVED, h.navigate())
        self.assertAction(result, A.START_SWEEP)
        self.assertNotIn(A.START_TURN, [a.kind for a in result.actions])

    def interrupt_wall(self, h, outcome):
        wall = Goal("wall", SimpleNamespace(kind="wall_view", yaw=.24))
        self.arrive_wall(h, wall)
        interrupted = h.m.operation_token
        h.confirm()
        result = h.send(outcome, h.m.operation_token)
        self.assertNotIn(A.FINISH_WALL_VIEW, [a.kind for a in result.actions])
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
        self.assertEqual(h.action(A.START_TURN).data["mode"], "wall_start")
        self.assertEqual(h.action(A.START_TURN).data["goal"], wall)
        self.assertFalse(h.send(E.SWEEP_DONE, interrupted).actions)
        return wall, h.m.operation_token

    def test_interrupted_wall_arc_realigns_then_stops_before_restarting(self):
        for outcome in (E.CONFIRM_FAILED, E.CONFIRM_SUCCEEDED):
            with self.subTest(outcome=outcome):
                h = Harness()
                wall, turn = self.interrupt_wall(h, outcome)
                if outcome == E.CONFIRM_SUCCEEDED:
                    reg = next(iter(h.m.pending_registrations))
                    h.send(E.REGISTRATION_RESULT, reg, accepted=True)
                self.assertFalse(h.send(E.TURN_DONE, turn + 1).actions)
                result = h.send(E.TURN_DONE, turn)
                self.assertAction(result, A.CANCEL_NAV)
                self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
                h.send(E.CANCEL_ACK, h.m.cancel_token)
                self.assertEqual(h.action(A.START_SWEEP).data["goal"], wall)
                result = h.send(E.SWEEP_DONE, h.m.operation_token)
                self.assertEqual(h.action(A.FINISH_WALL_VIEW).data,
                                 dict(goal=wall, swept=True, reason="sweep_done"))
                self.assertAction(result, A.SELECT_GOAL)

    def test_wall_arc_sensor_interruption_realigns_even_without_a_candidate(self):
        h = Harness()
        wall = Goal("wall", SimpleNamespace(kind="wall_view", yaw=.24))
        self.arrive_wall(h, wall)
        h.send(E.SENSOR_STALE)
        h.recovered()
        self.assertEqual(h.action(A.START_TURN).data["mode"], "wall_start")
        self.assertAction(h.send(E.TURN_SKIPPED, h.m.operation_token), A.START_SWEEP)

    def test_wall_realign_failure_or_timeout_skips_without_scanning_wrong_heading(self):
        for timeout in (False, True):
            with self.subTest(timeout=timeout):
                h = Harness()
                wall, turn = self.interrupt_wall(h, E.CONFIRM_FAILED)
                if timeout:
                    h.send(E.TICK, at=h.m.operation_deadline)
                else:
                    h.send(E.TURN_FAILED, turn)
                self.assertAction(h.last, A.CANCEL_NAV)
                self.assertFalse(h.send(E.TURN_DONE, turn).actions)
                result = h.send(E.CANCEL_ACK, h.m.cancel_token)
                report = h.action(A.FINISH_WALL_VIEW).data
                self.assertEqual(report["goal"], wall)
                self.assertFalse(report["swept"])
                self.assertEqual(report["reason"], "wall_start_timeout" if timeout else "wall_start_failed")
                self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
                self.assertEqual(h.m.recovery_count, 0)

    def test_wall_sweep_timeout_finishes_after_cancel_recovery(self):
        h = Harness()
        wall = Goal("wall", SimpleNamespace(kind="wall_view", yaw=.24))
        self.arrive_wall(h, wall)
        h.send(E.TICK, at=h.m.operation_deadline)
        h.send(E.CANCEL_FAILED, h.m.cancel_token)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.recovered()
        self.assertEqual(h.action(A.FINISH_WALL_VIEW).data,
                         dict(goal=wall, swept=False, reason="sweep_timeout"))
        self.assertAction(h.last, A.SELECT_GOAL)

    def test_live_wall_length_in_goal_data_requires_current_goal_and_nav_token(self):
        @dataclass(frozen=True)
        class WallCandidate:
            kind: str = "wall_view"
            expected_wall_length_m: float = 1.3

        strategy = FakeStrategy()
        h = Harness(strategy=strategy)
        nav = h.navigate(Goal("wall", WallCandidate()))
        h.send(E.TICK, current_wall_length_m=0., wall_gain_goal_id="old")
        h.send(E.TICK, current_wall_length_m=0., wall_gain_goal_id="wall", wall_gain_nav_token=nav - 1)
        self.assertEqual(h.m.goal.data.expected_wall_length_m, 1.3)
        h.send(E.TICK, at=6., current_wall_length_m=.65, current_gain_m2=None,
               wall_gain_goal_id="wall", wall_gain_nav_token=nav)
        self.assertEqual(strategy.calls[-1].goal.data.expected_wall_length_m, .65)
        self.assertIsNone(strategy.calls[-1].data["current_gain_m2"])

    def test_candidate_waits_for_cancel_then_resumes_same_goal(self):
        h = Harness()
        nav = h.navigate()
        original = h.m.goal
        result = h.send(E.CANDIDATE, target_id="A")
        self.assertEqual(h.m.phase, Phase.WAIT_CANCEL)
        self.assertAction(result, A.CANCEL_NAV)
        self.assertNotIn(A.START_CONFIRM, [a.kind for a in result.actions])
        h.send(E.TICK, at=h.at + 2)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.operation_deadline, h.at + h.m.config.confirmation_timeout_s)
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, evidence="opaque evidence")
        reg = h.action(A.SUBMIT_REGISTRATION)
        h.send(E.REGISTRATION_RESULT, reg.token, accepted=True)
        h.resume()
        self.assertEqual(h.m.goal, original)
        self.assertNotEqual(h.m.nav_token, nav)

    def test_candidate_during_sweep_cancels_sweep_before_confirmation(self):
        h = Harness()
        nav = h.navigate()
        h.send(E.NAV_ARRIVED, nav)
        old_sweep = h.m.operation_token
        h.send(E.CANDIDATE, target_id="A")
        h.send(E.SWEEP_DONE, old_sweep)
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.state, State.CONFIRM)

    def test_candidate_during_selection_requires_idle_cancel_ack(self):
        h = Harness()
        h.select_after_start()
        selection = h.m.selection_token
        h.send(E.CANDIDATE, target_id="A")
        h.send(E.GOAL_SELECTED, selection, goal=Goal("late"))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.state, State.CONFIRM)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        h.resume()
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_retry_requires_translation_and_cooldown_and_is_limited_per_board(self):
        h = Harness(config=replace(Config(), confirmation_retries=0))
        h.navigate()
        sign = dict(target_id="A", class_label="VALVE", position=(2., 0., .4))
        for index in range(4):
            pose = (.2 * index, 0., .5 * index)
            h.send(E.CANDIDATE, **sign, robot_pose=pose)
            h.send(E.CANCEL_ACK, h.m.cancel_token)
            h.send(E.TURN_SKIPPED, h.m.operation_token)
            self.assertEqual(h.action(A.START_CONFIRM).data["attempt"], index + 1)
            h.send(E.CONFIRM_FAILED, h.m.operation_token)
            failed_at = h.at
            h.resume()
            if index < 3:
                result = h.send(E.CANDIDATE, at=failed_at + 1., **sign, robot_pose=(pose[0]+.2, 0., 0.))
                self.assertEqual(result.records[-1].reason, "sign_cooldown")
                result = h.send(E.CANDIDATE, at=failed_at + 2., **sign, robot_pose=(pose[0], 0., 2.))
                self.assertEqual(result.records[-1].reason, "insufficient_translation")
        result = h.send(E.CANDIDATE, at=failed_at + 3., **sign, robot_pose=(1., 0., 0.))
        self.assertEqual(result.records[-1].reason, "sign_attempt_limit")
        # The temporary ID is free for a different physical board of this class.
        other = dict(sign, position=(2., 2., .4))
        self.assertAction(h.send(E.CANDIDATE, **other), A.CANCEL_NAV)

    def test_far_candidate_keeps_navigating_and_keeps_its_attempts(self):
        h = Harness(attempts=SignAttempts(max_range_m=2.5))
        token = h.navigate()
        sign = dict(target_id="A", class_label="ELECTRIC", position=(5., 0., .34))
        result = h.send(E.CANDIDATE, **sign, robot_pose=(0., 0., 0.))
        self.assertEqual(result.records[-1].reason, "sign_too_far")
        self.assertFalse(result.actions)
        self.assertEqual((h.m.state, h.m.nav_token), (State.EXPLORE, token))
        self.assertAction(h.send(E.CANDIDATE, **sign, robot_pose=(3., 0., 0.)), A.CANCEL_NAV)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        self.assertEqual(h.action(A.START_CONFIRM).data["attempt"], 1)

    def test_far_confirmation_has_its_own_budget_and_retry(self):
        h = Harness(attempts=SignAttempts(max_range_m=2.5, max_far_attempts=2))
        h.navigate()
        sign = dict(target_id="A", class_label="ELECTRIC", position=(5., 0., .34))
        self.assertAction(h.send(E.CANDIDATE, **sign, robot_pose=(0., 0., 0.)), A.CANCEL_NAV)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        start = h.action(A.START_CONFIRM).data
        self.assertEqual((start["attempt"], start["far"]), (0, True))
        entry = h.m.sign_record
        # A far failure still gets the 8 deg retry at the same stop.
        self.assertEqual(h.send(E.CONFIRM_FAILED, h.m.operation_token).records[-1].reason,
                         "confirmation_failed_try_offset")
        h.send(E.TURN_DONE, h.m.operation_token)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.state, State.CONFIRM)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        self.assertEqual((entry.far_attempts, entry.attempts), (2, 0))
        # Far attempts used up: keep exploring; nearer, the near budget is intact.
        failed_at = h.at
        h.resume()
        result = h.send(E.CANDIDATE, at=failed_at + 3., **sign, robot_pose=(.5, 0., 0.))
        self.assertEqual(result.records[-1].reason, "sign_too_far")
        self.assertFalse(result.actions)
        self.assertAction(h.send(E.CANDIDATE, **sign, robot_pose=(3., 0., 0.)), A.CANCEL_NAV)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        start = h.action(A.START_CONFIRM).data
        self.assertEqual((start["attempt"], start["far"]), (1, False))

    def test_time_stopped_for_a_sign_is_not_stagnation(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=30))
        h.navigate()
        progress = h.m.last_progress
        h.send(E.CANDIDATE, at=10., **self.sign)
        h.send(E.CANCEL_ACK, h.m.cancel_token, at=11.)
        h.send(E.TURN_SKIPPED, h.m.operation_token, at=12.)
        h.send(E.CONFIRM_FAILED, h.m.operation_token, at=21.)  # Offset retry at the same stop.
        h.send(E.TURN_DONE, h.m.operation_token, at=22.)
        h.send(E.CANCEL_ACK, h.m.cancel_token, at=23.)
        # Past the old limit while confirming: not stagnation.
        self.assertEqual(h.send(E.TICK, at=progress + 31.).records[-1].reason, "confirming")
        h.send(E.CONFIRM_FAILED, h.m.operation_token, at=progress + 32.)
        self.assertEqual(h.m.state, State.RESUME)
        stopped = progress + 32. - 10.
        self.assertAlmostEqual(h.m.sign_stop_s, stopped)
        self.assertAlmostEqual(h.m.last_progress, progress + stopped)
        h.send(E.GOAL_VALIDATED, h.m.validation_token, at=progress + 32.2, valid=True)
        # The 10 s before the stop and the time after it still count.
        self.assertEqual(h.send(E.TICK, at=progress + stopped + 29.).state, State.EXPLORE)
        self.assertTerminal(h.send(E.TICK, at=progress + stopped + 30.), "persistent_stagnation")

    def store_far(self, **config):
        h = Harness(required_ids=["A"], config=replace(Config(), confirmation_retries=0, **config),
                    attempts=SignAttempts(max_range_m=2.5, max_far_attempts=4))
        sign = dict(target_id="A", class_label="VALVE", position=(5., 0., .34))
        h.navigate()
        h.send(E.CANDIDATE, **sign, robot_pose=(0., 0., 0.))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        self.assertEqual(h.action(A.START_CONFIRM).data["far_attempts"], 1)
        evidence = dict(position=(5.125, 0., .34), confirmed_at=h.at, image_refs=("far1", "far2", "far3"))
        result = h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, evidence=evidence)
        self.assertNotIn(A.SUBMIT_REGISTRATION, [a.kind for a in result.actions])
        self.assertEqual(h.action(A.STORE_PROVISIONAL).data, {
            "target_id": "A", "evidence": evidence, "confirm_distance_m": 5.})
        self.assertEqual(h.m.registered_ids, set())
        self.assertFalse(h.m.complete)
        entry = h.m.attempts.pending_revisit()
        self.assertEqual((entry.attempts, entry.far_attempts, entry.provisional), (0, 0, True))
        self.assertEqual((entry.position, entry.failed_pose), (evidence["position"], (0., 0., 0.)))
        return h, dict(sign, position=entry.position)

    def test_provisional_accepts_near_boundary_and_discards_only_after_registration(self):
        h, sign = self.store_far()
        h.resume()
        result = h.send(E.CANDIDATE, **sign, robot_pose=(1., 0., 0.))
        self.assertEqual(result.records[-1].reason, "sign_too_far")
        self.assertFalse(result.actions)
        h.send(E.CANDIDATE, **sign, robot_pose=(2.625, 0., 0.))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        start = h.action(A.START_CONFIRM).data
        self.assertEqual((start["attempt"], start["far"], start["far_attempts"]), (1, False, 0))
        evidence = dict(position=(5.01, .01, .34), image_refs=("near1", "near2", "near3"))
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, evidence=evidence)
        submit = h.action(A.SUBMIT_REGISTRATION)
        self.assertEqual(submit.data, dict(target_id="A", evidence=evidence,
                                          confirm_source="near", confirm_distance_m=2.5))
        self.assertIn("A", h.m.provisional)
        result = h.send(E.REGISTRATION_RESULT, submit.token, accepted=True)
        self.assertTerminal(result, "all_required_ids_registered", True)
        self.assertAction(result, A.DISCARD_PROVISIONAL)
        self.assertNotIn(A.SUBMIT_REGISTRATION, [a.kind for a in result.actions])
        self.assertFalse(h.m.provisional)
        self.assertIsNone(h.m.attempts.pending_revisit())

    def test_provisional_near_trigger_that_stops_far_cannot_start_confirmation(self):
        h, sign = self.store_far()
        h.resume()
        h.send(E.CANDIDATE, **sign, robot_pose=(2.64, 0., 0.))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        result = h.send(E.TURN_SKIPPED, h.m.operation_token, robot_pose=(2.5, 0., 0.))
        self.assertEqual(result.records[-1].reason, "confirmation_range_unavailable")
        self.assertNotIn(A.START_CONFIRM, [a.kind for a in result.actions])
        self.assertEqual(h.m.provisional["A"].entry.attempts, 0)

    def test_near_failure_preserves_provisional_identity_for_next_near_sighting(self):
        h, sign = self.store_far()
        h.resume()
        # Both sightings lie within the reserved 0.5 m cluster, on opposite
        # sides of its centre. Their distance from each other exceeds 0.5 m.
        h.send(E.CANDIDATE, **dict(sign, position=(5.5, 0., .34)), robot_pose=(3.5, 0., 0.))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        self.assertEqual(h.m.provisional["A"].entry.position, sign["position"])
        h.resume()
        second = dict(sign, position=(4.75, 0., .34))
        h.send(E.CANDIDATE, at=h.at + 3., **second, robot_pose=(2.25, 0., 0.))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        start = h.action(A.START_CONFIRM).data
        self.assertEqual((start["attempt"], start["far"]), (2, False))
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, evidence=second)
        self.assertEqual(h.action(A.SUBMIT_REGISTRATION).data["confirm_distance_m"], 2.5)

    def test_provisional_keeps_exploring_then_falls_back_for_every_termination(self):
        for reason in ("exploration_exhausted_incomplete", "time_budget", "persistent_stagnation",
                       "unrecoverable_fault"):
            with self.subTest(reason=reason):
                h, _ = self.store_far(no_goal_rechecks=0)
                h.resume(valid=False)
                held = h.m.provisional["A"]
                if reason == "exploration_exhausted_incomplete":
                    # No near pose can be reached; the selector has exhausted this revisit.
                    self.assertIs(h.m.attempts.next_revisit(), held.entry)
                    self.assertIsNone(h.m.attempts.next_revisit())
                    result = h.send(E.NO_GOAL, h.m.selection_token)
                elif reason == "persistent_stagnation":
                    result = h.send(E.TICK, at=h.at + h.m.config.stagnation_timeout_s)
                else:
                    result = h.send(E.FATAL if reason == "unrecoverable_fault" else E.BUDGET_EXHAUSTED)
                self.assertTerminal(result, reason)
                actions = [a.kind for a in result.actions]
                self.assertLess(actions.index(A.SUBMIT_REGISTRATION), actions.index(A.SAVE_RESULT))
                self.assertEqual(h.action(A.SUBMIT_REGISTRATION).data, {
                    "target_id": "A", "evidence": held.evidence,
                    "confirm_source": "far_fallback", "confirm_distance_m": 5.})
                self.assertFalse(h.send(E.TICK).actions)

    def test_provisional_reframes_for_revisit_and_fallback_and_keeps_original_history(self):
        h, _ = self.store_far()
        original = h.action(A.STORE_PROVISIONAL).data["evidence"]
        shift = SimpleNamespace(position=lambda pos: (pos[0] + 2., *pos[1:]),
                                pose=lambda pose: (pose[0] + 2., *pose[1:]))
        h.m.reframe_sign_memory(shift)
        self.assertEqual(h.m.attempts.pending_revisit().position[0], 7.125)
        h.send(E.FATAL)
        fallback = h.action(A.SUBMIT_REGISTRATION).data["evidence"]
        self.assertEqual(fallback, dict(original, position=(7.125, 0., .34)))
        self.assertEqual(original["position"][0], 5.125)

    def test_progress_during_a_sign_stop_restarts_the_clock(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=30, confirmation_retries=0))
        h.navigate()
        h.send(E.CANDIDATE, at=10., **self.sign)
        h.send(E.CANCEL_ACK, h.m.cancel_token, at=11.)
        h.send(E.TURN_SKIPPED, h.m.operation_token, at=12.)
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token, at=14.)
        token = h.action(A.SUBMIT_REGISTRATION).token
        h.send(E.GOAL_VALIDATED, h.m.validation_token, at=14.2, valid=True)
        h.send(E.CANDIDATE, at=14.5, target_id="B", class_label="EXIT", position=(3., 1., .5),
               robot_pose=(0., 0., 0.))
        # A's registration is accepted while the robot is stopped for B.
        h.send(E.REGISTRATION_RESULT, token, at=15., accepted=True)
        self.assertEqual(h.m.last_progress, 15.)
        h.send(E.CANCEL_ACK, h.m.cancel_token, at=16.)
        h.send(E.TURN_SKIPPED, h.m.operation_token, at=16.5)
        h.send(E.CONFIRM_FAILED, h.m.operation_token, at=25.)
        self.assertEqual(h.m.state, State.RESUME)
        self.assertEqual(h.m.last_progress, 25.)
        self.assertAlmostEqual(h.m.sign_stop_s, 4. + 10.5)
        self.assertIsNone(h.m._sign_since)

    def test_interrupted_sweep_is_repeated_without_goal_validation(self):
        h = Harness()
        h.send(E.NAV_ARRIVED, h.navigate())
        old_sweep = h.m.operation_token
        h.confirm()
        result = h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token)
        kinds = [a.kind for a in result.actions]
        self.assertEqual(result.state, State.VIEWPOINT_SWEEP)
        self.assertIn(A.START_SWEEP, kinds)
        self.assertNotIn(A.VALIDATE_GOAL, kinds)
        self.assertNotEqual(old_sweep, h.m.operation_token)
        h.send(E.SWEEP_DONE, old_sweep)  # Stale completion of the interrupted sweep.
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        h.send(E.SWEEP_DONE, h.m.operation_token)
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_interrupted_sweep_is_repeated_after_failed_confirmation_and_recovery(self):
        h = Harness()
        h.send(E.NAV_ARRIVED, h.navigate())
        h.confirm()
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        h = Harness()
        h.send(E.NAV_ARRIVED, h.navigate())
        h.confirm()
        h.send(E.SENSOR_STALE)
        h.recovered()
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)

    def test_candidate_while_navigating_still_validates_goal(self):
        h = Harness()
        h.navigate()
        h.confirm()
        result = h.send(E.CONFIRM_FAILED, h.m.operation_token)
        self.assertEqual(result.state, State.RESUME)
        self.assertAction(result, A.VALIDATE_GOAL)

    def test_pending_and_registered_ids_do_not_trigger_confirmation(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token)
        reg = h.action(A.SUBMIT_REGISTRATION)
        h.resume()
        self.assertEqual(h.send(E.CANDIDATE, target_id="A").records[-1].reason, "registration_pending")
        h.send(E.REGISTRATION_RESULT, reg.token, accepted=True)
        self.assertEqual(h.send(E.CANDIDATE, target_id="A").records[-1].reason, "already_registered")

    def test_registration_rejection_counts_failure(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token)
        token = h.action(A.SUBMIT_REGISTRATION).token
        h.send(E.REGISTRATION_RESULT, token, accepted=False)
        self.assertNotIn("A", h.m.registered_ids)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)
        h.send(E.REGISTRATION_RESULT, token, accepted=False)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)

    def test_confirmation_timeout_enters_resume(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.TICK, at=h.m.operation_deadline)
        self.assertEqual(h.m.state, State.RESUME)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)

    def test_explicit_confirmation_timeout(self):
        h = Harness()
        h.navigate()
        token = h.confirm()
        h.send(E.CONFIRM_TIMEOUT, token)
        self.assertEqual(h.m.state, State.RESUME)

    def test_late_confirmation_success_is_failure(self):
        h = Harness()
        h.navigate()
        token = h.confirm()
        result = h.send(E.CONFIRM_SUCCEEDED, token, at=h.m.operation_deadline)
        self.assertNotIn(A.SUBMIT_REGISTRATION, [a.kind for a in result.actions])
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)

    def test_cancel_failed_enters_recovery_and_stale_ack_cannot_confirm(self):
        h = Harness()
        h.navigate()
        h.send(E.CANDIDATE, target_id="A")
        cancel = h.m.cancel_token
        h.send(E.CANCEL_FAILED, cancel)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.send(E.CANCEL_ACK, cancel)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        self.assertNotIn(A.START_CONFIRM, [a.kind for a in h.last.actions])

    def test_cancel_deadline_enters_recovery(self):
        h = Harness()
        h.navigate()
        h.send(E.CANDIDATE, target_id="A")
        h.send(E.TICK, at=h.m.cancel_deadline)
        self.assertEqual(h.m.state, State.HALT_RECOVER)

    def test_invalid_saved_goal_requests_new_selection(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        result = h.resume(valid=False)
        self.assertEqual(result.phase, Phase.SELECTING)
        self.assertAction(result, A.SELECT_GOAL)

    def test_sensor_loss_during_confirmation_counts_one_failure_on_recovery(self):
        h = Harness()
        h.navigate()
        old_confirm = h.confirm()
        h.send(E.SENSOR_STALE)
        self.assertEqual(h.m.recovery_source[0], State.CONFIRM)
        self.assertIsNone(h.m.attempts.match("A", None, "A").failed_at)
        h.send(E.CONFIRM_SUCCEEDED, old_confirm)
        h.recovered()
        self.assertEqual(h.m.state, State.RESUME)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)
        h.send(E.SENSOR_RECOVERED)
        self.assertEqual(h.m.attempts.match("A", None, "A").attempts, 1)
        self.assertIsNotNone(h.m.attempts.match("A", None, "A").failed_at)

    def test_navigation_recovery_requires_ack_health_and_external_validity(self):
        h = Harness()
        nav = h.navigate()
        h.send(E.SENSOR_STALE)
        h.send(E.SENSOR_RECOVERED)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertAction(h.last, A.VALIDATE_GOAL)
        h.send(E.GOAL_VALIDATED, h.m.validation_token, valid=True)
        self.assertEqual(h.m.phase, Phase.NAVIGATING)
        self.assertNotEqual(nav, h.m.nav_token)

    def test_recovery_invalid_goal_selects_another(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.recovered()
        h.send(E.GOAL_VALIDATED, h.m.validation_token, valid=False)
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_repeated_stale_does_not_reset_recovery_deadline(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        deadline = h.m.recovery_deadline
        h.send(E.SENSOR_STALE)
        self.assertEqual(h.m.recovery_deadline, deadline)
        self.assertEqual(h.m.recovery_count, 1)

    def test_new_stale_invalidates_pending_recovery_validity(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.recovered()
        token = h.m.validation_token
        h.send(E.SENSOR_STALE)
        h.send(E.GOAL_VALIDATED, token, valid=True)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.send(E.SENSOR_RECOVERED)
        self.assertNotEqual(token, h.m.validation_token)

    def test_recovery_returns_to_sweep_with_new_scan_token(self):
        h = Harness()
        h.send(E.NAV_ARRIVED, h.navigate())
        old = h.m.operation_token
        h.send(E.SENSOR_STALE)
        h.recovered()
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        self.assertNotEqual(old, h.m.operation_token)

    def test_recovery_limit(self):
        h = Harness(config=replace(Config(), recovery_limit=1))
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.recovered()
        h.send(E.GOAL_VALIDATED, h.m.validation_token, valid=True)
        self.assertTerminal(h.send(E.SENSOR_STALE), "recovery_limit")

    def test_recovery_timeout_after_cancel(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertTerminal(h.send(E.TICK, at=h.m.recovery_deadline), "recovery_timeout")

    def test_late_sensor_recovery_cannot_bypass_deadline(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertTerminal(h.send(E.SENSOR_RECOVERED, at=h.m.recovery_deadline), "recovery_timeout")

    def test_unacknowledged_recovery_cancellation_terminates(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        self.assertTerminal(h.send(E.TICK, at=h.m.cancel_deadline), "unrecoverable_cancel_failure")

    def test_no_goal_bounded_rechecks_are_incomplete(self):
        h = Harness(config=replace(Config(), no_goal_rechecks=2))
        h.select_after_start()
        for attempt in range(3):
            result = h.send(E.NO_GOAL, h.m.selection_token)
            if attempt < 2:
                self.assertEqual(result.state, State.EXPLORE)
                h.send(E.TICK, at=h.m.recheck_at)
                self.assertAction(h.last, A.SELECT_GOAL)
        self.assertTerminal(result, "exploration_exhausted_incomplete")

    def test_duplicate_no_goal_does_not_consume_recheck_budget(self):
        h = Harness()
        h.select_after_start()
        token = h.m.selection_token
        h.send(E.NO_GOAL, token)
        h.send(E.NO_GOAL, token)
        self.assertEqual(h.m.no_goal_count, 1)

    def test_budget_priority_in_every_active_state_and_cancel_phase(self):
        for desired in [s for s in State if s not in (State.COMPLETED, State.TERMINATED)] + [Phase.WAIT_CANCEL]:
            with self.subTest(state=desired):
                h = Harness()
                if desired != State.INIT:
                    h.navigate()
                if desired == State.VIEWPOINT_SWEEP:
                    h.send(E.NAV_ARRIVED, h.m.nav_token)
                elif desired in (State.CONFIRM, State.RESUME):
                    h.confirm()
                    if desired == State.RESUME:
                        h.send(E.CONFIRM_FAILED, h.m.operation_token)
                elif desired == State.TURNING:
                    h.send(E.CANDIDATE, target_id='A', position=(1., 0., .5))
                    h.send(E.CANCEL_ACK, h.m.cancel_token)
                elif desired == State.HALT_RECOVER:
                    h.send(E.SENSOR_STALE)
                elif desired == Phase.WAIT_CANCEL:
                    h.send(E.CANDIDATE, target_id="A")
                result = h.m.dispatch_many([
                    Event(E.REGISTERED_IDS, h.at + 1, data={"ids": ["A", "B"]}),
                    Event(E.SENSOR_STALE, h.at + 1),
                    Event(E.BUDGET_EXHAUSTED, h.at + 1),
                ])
                self.assertTerminal(result, "time_budget")

    def test_automatic_budget_preempts_success_at_boundary(self):
        h = Harness()
        self.assertTerminal(h.send(E.REGISTERED_IDS, at=600, ids=["A", "B"]), "time_budget")

    def test_sensor_priority_preserves_registration_fact_without_completing_batch(self):
        h = Harness()
        h.navigate()
        result = h.m.dispatch_many([
            Event(E.REGISTERED_IDS, 1., data={"ids": ["A", "B"]}),
            Event(E.SENSOR_STALE, 1.),
        ])
        self.assertEqual(result.state, State.HALT_RECOVER)
        self.assertTrue(h.m.complete)
        self.assertNotIn(A.SAVE_RESULT, [a.kind for a in result.actions])
        self.assertTerminal(h.send(E.TICK, at=2.), "all_required_ids_registered", True)

    def test_incomplete_registration_does_not_drop_simultaneous_navigation_result(self):
        h = Harness()
        nav = h.navigate()
        result = h.m.dispatch_many([
            Event(E.NAV_ARRIVED, 1., nav),
            Event(E.REGISTERED_IDS, 1., data={"ids": ["A"]}),
        ])
        self.assertEqual(result.state, State.VIEWPOINT_SWEEP)
        self.assertEqual(h.m.registered_ids, {"A"})

    def test_repeated_stale_retains_priority_over_completion(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        result = h.m.dispatch_many([
            Event(E.REGISTERED_IDS, 1., data={"ids": ["A", "B"]}),
            Event(E.SENSOR_STALE, 1.),
        ])
        self.assertEqual(result.state, State.HALT_RECOVER)

    def test_fatal_preempts_candidate_and_saves_failure(self):
        h = Harness()
        h.navigate()
        result = h.m.dispatch_many([
            Event(E.CANDIDATE, 1., data={"target_id": "A"}), Event(E.FATAL, 1.),
        ])
        self.assertTerminal(result, "unrecoverable_fault")

    def test_expired_cancel_ack_cannot_start_confirmation(self):
        h = Harness()
        h.navigate()
        h.send(E.CANDIDATE, target_id="A")
        result = h.send(E.CANCEL_ACK, h.m.cancel_token, at=h.m.cancel_deadline)
        self.assertEqual(result.state, State.HALT_RECOVER)
        self.assertNotIn(A.START_CONFIRM, [a.kind for a in result.actions])

    def test_recovery_goal_validity_timeout_selects_again(self):
        h = Harness()
        h.navigate()
        h.send(E.SENSOR_STALE)
        h.recovered()
        h.send(E.TICK, at=h.m.validation_deadline)
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_late_navigation_arrival_does_not_bypass_timeout(self):
        h = Harness()
        nav = h.navigate()
        result = h.send(E.NAV_ARRIVED, nav, at=h.m.goal_started_at + 60.)
        self.assertEqual(result.phase, Phase.SELECTING)
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
        self.assertEqual(h.m.recovery_count, 0)

    def test_sensor_recovery_from_init_selection_and_resume(self):
        for source in (State.INIT, Phase.SELECTING, State.RESUME):
            with self.subTest(source=source):
                h = Harness()
                if source == Phase.SELECTING:
                    h.select_after_start()
                elif source == State.RESUME:
                    h.navigate()
                    h.confirm()
                    h.send(E.CONFIRM_FAILED, h.m.operation_token)
                h.send(E.SENSOR_STALE)
                h.recovered()
                if source == Phase.SELECTING:
                    self.assertEqual(h.m.phase, source)
                else:
                    self.assertEqual(h.m.state, source)

    def test_bad_strategy_output_and_exception_end_safely(self):
        class BrokenStrategy:
            def __init__(self, raises):
                self.raises = raises

            def reassess(self, context):
                if self.raises:
                    raise RuntimeError("synthetic policy fault")
                return "not a Decision"

        for raises in (False, True):
            h = Harness(strategy=BrokenStrategy(raises))
            h.navigate()
            result = h.send(E.TICK, at=6.)
            self.assertTerminal(result, "strategy_exception" if raises else "invalid_strategy_decision")

    def test_completion_priority_over_candidate_and_navigation(self):
        h = Harness()
        nav = h.navigate()
        result = h.m.dispatch_many([
            Event(E.NAV_ARRIVED, 1., nav),
            Event(E.CANDIDATE, 1., data={"target_id": "A"}),
            Event(E.REGISTERED_IDS, 1., data={"ids": ["A", "B"]}),
        ])
        self.assertTerminal(result, "all_required_ids_registered", True)
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])

    def test_candidate_priority_over_arrival_and_reassessment(self):
        fake = FakeStrategy(Goal("Q"))
        h = Harness(strategy=fake)
        nav = h.navigate()
        result = h.m.dispatch_many([
            Event(E.TICK, 6.), Event(E.NAV_ARRIVED, 6., nav),
            Event(E.CANDIDATE, 6., data={"target_id": "A"}),
        ])
        self.assertEqual(result.phase, Phase.WAIT_CANCEL)
        self.assertFalse(fake.calls)
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])

    def test_navigation_priority_over_reassessment(self):
        fake = FakeStrategy(Goal("Q"))
        h = Harness(strategy=fake)
        nav = h.navigate()
        result = h.m.dispatch_many([Event(E.TICK, 6.), Event(E.NAV_ARRIVED, 6., nav)])
        self.assertEqual(result.state, State.VIEWPOINT_SWEEP)
        self.assertFalse(fake.calls)

    def test_baseline_always_holds(self):
        strategy = BaselineStrategy()
        for data in ({}, {"current_gain": 0., "alternative": Goal("better")}):
            self.assertEqual(strategy.reassess(ReassessmentContext(10, Goal("P"), 0, data)), Decision.hold())
        h = Harness(strategy=strategy)
        nav = h.navigate()
        for when in (6., 10., 20.):
            self.assertFalse(h.send(E.TICK, at=when).actions)
            self.assertEqual(nav, h.m.nav_token)

    def test_fake_switch_waits_for_cancel_and_ignores_old_nav_results(self):
        fake = FakeStrategy(Goal("Q"))
        h = Harness(strategy=fake)
        old_nav = h.navigate()
        result = h.send(E.TICK, at=6.)
        self.assertAction(result, A.CANCEL_NAV)
        self.assertNotIn(A.SEND_NAV, [a.kind for a in result.actions])
        h.send(E.NAV_ARRIVED, old_nav)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.goal.goal_id, "Q")
        new_nav = h.m.nav_token
        h.send(E.NAV_FAILED, old_nav)
        self.assertEqual(h.m.nav_token, new_nav)

    def test_strategy_minimum_hold_and_reassessment_interval(self):
        fake = FakeStrategy()
        h = Harness(strategy=fake)
        h.navigate()
        h.send(E.TICK, at=4.)
        self.assertFalse(fake.calls)
        h.send(E.TICK, at=6.)
        h.send(E.TICK, at=6.2)
        self.assertEqual(len(fake.calls), 1)
        h.send(E.TICK, at=7.)
        self.assertEqual(len(fake.calls), 2)

    def test_strategy_never_called_during_sweep_or_confirmation(self):
        for state in (State.VIEWPOINT_SWEEP, State.CONFIRM):
            with self.subTest(state=state):
                fake = FakeStrategy(Goal("Q"))
                h = Harness(strategy=fake)
                h.navigate()
                if state == State.CONFIRM:
                    h.confirm()
                else:
                    h.send(E.NAV_ARRIVED, h.m.nav_token)
                h.send(E.TICK, at=6.)
                self.assertEqual(h.m.state, state)
                self.assertFalse(fake.calls)

    def test_same_goal_switch_is_hold(self):
        h = Harness(strategy=FakeStrategy(Goal("P")))
        nav = h.navigate()
        self.assertFalse(h.send(E.TICK, at=6.).actions)
        self.assertEqual(nav, h.m.nav_token)

    def test_terminal_states_are_absorbing_with_no_repeated_save(self):
        for success in (False, True):
            h = Harness()
            end = (h.send(E.REGISTERED_IDS, ids=["A", "B"]) if success
                   else h.send(E.FATAL))
            for kind in E:
                result = h.m.dispatch(Event(kind, 0))  # Late event also ignored.
                self.assertEqual(result.state, end.state)
                self.assertFalse(result.actions)

    def test_heterogeneous_hashable_ids_including_none(self):
        h = Harness(required_ids=[7, "exit-label", ("panel", 2), None])
        h.navigate()
        h.confirm(None)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        self.assertEqual(h.m.attempts.match(None, None, (None,)).attempts, 1)
        result = h.send(E.REGISTERED_IDS, ids=[7, "exit-label", ("panel", 2), None])
        self.assertTerminal(result, "all_required_ids_registered", True)

    def test_transition_records_include_phase_actions_event_time_reason(self):
        h = Harness()
        h.navigate()
        h.confirm()
        self.assertEqual(len(h.m.history), 5)
        record = h.m.history[-1]
        self.assertEqual(record.at, h.at)
        self.assertEqual(record.old_state, State.EXPLORE)
        self.assertEqual(record.old_phase, Phase.WAIT_CANCEL)
        self.assertEqual(record.event, E.CANCEL_ACK)
        self.assertEqual(record.new_state, State.CONFIRM)
        self.assertEqual(record.actions, h.last.actions)
        self.assertTrue(record.reason)

    def test_invalid_time_batch_and_configuration_rejected(self):
        h = Harness()
        h.navigate()
        for value in (-1, float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                h.send(E.TICK, at=value)
        with self.assertRaises(ValueError):
            h.m.dispatch_many([Event(E.TICK, 1), Event(E.TICK, 2)])
        with self.assertRaises(ValueError):
            Config(recovery_limit=-1)
        with self.assertRaises(ValueError):
            Config(cancel_timeout_s=0)
        with self.assertRaises(ValueError):
            MissionMachine([])

    def test_stagnation_terminates_without_success(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=3))
        h.navigate()
        self.assertTerminal(h.send(E.TICK, at=4.), "persistent_stagnation")

    def test_missing_registration_ack_is_bounded(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.CONFIRM_SUCCEEDED, h.m.operation_token)
        token = h.action(A.SUBMIT_REGISTRATION).token
        deadline = h.m.pending_registrations[token][1]
        self.assertTerminal(h.send(E.TICK, at=deadline), "registration_ack_timeout")

    def test_resume_validation_timeout_selects_again(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        h.send(E.TICK, at=h.m.validation_deadline)
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_navigation_failure_reselects_without_recovery(self):
        h = Harness()
        nav = h.navigate()
        failed = h.m.goal
        result = h.send(E.NAV_FAILED, nav)
        self.assertEqual(result.phase, Phase.SELECTING)
        self.assertEqual(h.action(A.SELECT_GOAL).data["failed_goal"], failed)
        self.assertNotIn(A.CANCEL_NAV, [a.kind for a in result.actions])
        self.assertEqual(h.m.recovery_count, 0)

    def test_navigation_timeout_cancels_then_reselects_without_recovery(self):
        for kind in (E.NAV_TIMEOUT, E.TICK):
            with self.subTest(event=kind):
                h = Harness()
                nav = h.navigate()
                failed = h.m.goal
                result = h.send(kind, nav, at=61 if kind == E.TICK else 1.)
                self.assertEqual(result.phase, Phase.WAIT_CANCEL)
                self.assertAction(result, A.CANCEL_NAV)
                self.assertNotIn(A.SELECT_GOAL, [a.kind for a in result.actions])
                h.send(E.CANCEL_ACK, h.m.cancel_token)
                self.assertEqual(h.m.phase, Phase.SELECTING)
                self.assertEqual(h.action(A.SELECT_GOAL).data["failed_goal"], failed)
                self.assertEqual(h.m.recovery_count, 0)

    def test_many_navigation_failures_do_not_hit_recovery_limit(self):
        h = Harness()
        h.select_after_start()
        for index in range(6):  # Twice the default recovery_limit.
            nav = h.navigate(Goal(index))
            h.send(E.NAV_FAILED, nav)
            self.assertEqual(h.m.phase, Phase.SELECTING)
        self.assertEqual(h.m.recovery_count, 0)

    def test_timeout_cancel_not_acknowledged_enters_recovery_then_selects(self):
        h = Harness()
        nav = h.navigate()
        h.send(E.NAV_TIMEOUT, nav)
        h.send(E.TICK, at=h.m.cancel_deadline)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.recovered()
        self.assertEqual(h.m.state, State.RESUME)
        h.send(E.TICK)
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_navigation_failures_remain_bounded_by_stagnation(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=30))
        h.select_after_start()
        for index in range(3):
            h.send(E.NAV_FAILED, h.navigate(Goal(index)), at=h.at + 8)
        self.assertTerminal(h.send(E.TICK, at=31.), "persistent_stagnation")

    def test_selection_timeout_is_bounded_by_recovery(self):
        h = Harness()
        h.select_after_start()
        h.send(E.TICK, at=h.m.selection_deadline)
        self.assertEqual(h.m.state, State.HALT_RECOVER)

    # Sweep outcomes (2026-11-26): a refused or timed-out rotation is an ordinary
    # exploration outcome. It never uses recovery and is never repeated in place.
    def sweeping(self, h):
        h.send(E.NAV_ARRIVED, h.navigate())
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        return h.m.operation_token

    def test_failed_sweep_selects_next_goal_without_recovery(self):
        h = Harness()
        result = h.send(E.SWEEP_FAILED, self.sweeping(h), status=6, error=703)
        self.assertEqual((result.state, result.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertNotIn("failed_goal", h.action(A.SELECT_GOAL).data)  # Selector already deferred it.
        self.assertNotIn(A.START_SWEEP, [a.kind for a in result.actions])
        self.assertEqual(result.records[-1].reason, "sweep_failed_skipped")
        self.assertEqual(h.m.recovery_count, 0)

    def test_repeated_blocked_sweeps_never_reach_recovery_limit(self):
        # tf_restamp_02: Spin refused four times (703) ended the run by recovery_limit.
        h = Harness(config=replace(Config(), recovery_limit=1))
        h.select_after_start()
        for index in range(6):
            h.send(E.GOAL_SELECTED, h.m.selection_token, goal=Goal(index))
            h.send(E.NAV_ARRIVED, h.m.nav_token)
            h.send(E.SWEEP_FAILED, h.m.operation_token, status=6, error=703)
            self.assertEqual((h.m.state, h.m.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertEqual(h.m.recovery_count, 0)

    def test_failed_sweep_does_not_count_as_progress(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=30))
        h.select_after_start()
        h.send(E.GOAL_SELECTED, h.m.selection_token, goal=Goal(0))
        h.send(E.NAV_ARRIVED, h.m.nav_token, at=5.)
        h.send(E.SWEEP_FAILED, h.m.operation_token, at=6.)
        self.assertEqual(h.m.last_progress, 5.)
        self.assertTerminal(h.send(E.TICK, at=35.), "persistent_stagnation")

    def test_stale_or_tokenless_sweep_failure_is_ignored(self):
        h = Harness()
        token = self.sweeping(h)
        h.send(E.SWEEP_FAILED, token + 100)
        h.send(E.SWEEP_FAILED)
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        self.assertEqual(h.m.operation_token, token)

    def test_sweep_timeout_cancels_then_selects_without_recovery(self):
        h = Harness()
        old = self.sweeping(h)
        result = h.send(E.TICK, at=h.m.operation_deadline)
        self.assertEqual(result.state, State.VIEWPOINT_SWEEP)
        self.assertAction(result, A.STOP)
        self.assertAction(result, A.CANCEL_NAV)
        h.send(E.SWEEP_DONE, old)  # Late completion behind the barrier is ignored.
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        result = h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual((result.state, result.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertNotIn("failed_goal", h.action(A.SELECT_GOAL).data)
        self.assertEqual(h.m.recovery_count, 0)

    def test_sweep_timeout_without_cancel_ack_enters_recovery(self):
        h = Harness()
        self.sweeping(h)
        h.send(E.TICK, at=h.m.operation_deadline)
        h.send(E.CANCEL_FAILED, h.m.cancel_token)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        self.assertEqual(h.m.recovery_count, 1)

    def test_late_sweep_done_moves_on_without_recovery(self):
        h = Harness()
        token = self.sweeping(h)
        result = h.send(E.SWEEP_DONE, token, at=h.m.operation_deadline)
        self.assertEqual((result.state, result.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertEqual(result.records[-1].reason, "sweep_done_after_deadline")
        self.assertEqual(h.m.recovery_count, 0)

    def test_blocked_resweep_after_confirmation_moves_on(self):
        h = Harness()
        self.sweeping(h)
        h.send(E.CONFIRM_FAILED, h.confirm())  # Candidate interrupted the sweep.
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        result = h.send(E.SWEEP_FAILED, h.m.operation_token, status=6, error=703)
        self.assertEqual((result.state, result.phase), (State.EXPLORE, Phase.SELECTING))

    def test_blocked_resweep_after_sensor_recovery_moves_on(self):
        h = Harness()
        self.sweeping(h)
        h.send(E.SENSOR_STALE)
        h.recovered()
        self.assertEqual(h.m.state, State.VIEWPOINT_SWEEP)
        result = h.send(E.SWEEP_FAILED, h.m.operation_token, status=6, error=703)
        self.assertEqual((result.state, result.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertEqual(h.m.recovery_count, 1)  # Only the sensor fault used recovery.


if __name__ == "__main__":
    unittest.main()
