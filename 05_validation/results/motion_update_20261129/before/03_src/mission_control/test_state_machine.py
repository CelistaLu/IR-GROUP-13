"""Synthetic-event tests only: no ROS, truth, real time, sleeps or robot I/O."""
from dataclasses import replace
import unittest

try:
    from .state_machine import (ActionKind as A, Config, Event, EventKind as E,
                                MissionMachine, Phase, State)
    from .strategies import BaselineStrategy, Decision, Goal, ReassessmentContext
except ImportError:
    from state_machine import (ActionKind as A, Config, Event, EventKind as E,
                               MissionMachine, Phase, State)
    from strategies import BaselineStrategy, Decision, Goal, ReassessmentContext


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

    def navigate(self, goal=None):
        if self.m.state == State.INIT:
            self.send(E.SYSTEM_READY)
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
        h.send(E.SYSTEM_READY)
        selection = h.m.selection_token
        h.send(E.CANDIDATE, target_id="A")
        h.send(E.GOAL_SELECTED, selection, goal=Goal("late"))
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        self.assertEqual(h.m.state, State.CONFIRM)
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        h.resume()
        self.assertEqual(h.m.phase, Phase.SELECTING)

    def test_retry_cooldown_then_long_cooldown_never_abandons_id(self):
        cfg = replace(Config(), confirmation_retries=1, confirmation_cooldown_s=2,
                      confirmation_long_cooldown_s=20)
        h = Harness(config=cfg)
        h.navigate()
        for attempt in (1, 2, 3, 4):
            h.confirm()
            self.assertEqual(h.m.state, State.CONFIRM)
            failed_at = h.send(E.CONFIRM_FAILED, h.m.operation_token).records[-1].at
            self.assertEqual(h.m.failures["A"], attempt)
            expected = 2 if attempt < 2 else 20  # Short, then long from the limit on.
            self.assertAlmostEqual(h.m.cooldown_until["A"], failed_at + expected)
            h.resume()
            result = h.send(E.CANDIDATE, target_id="A", at=failed_at + expected - .5)
            self.assertEqual(result.records[-1].reason, "candidate_cooling_down")
            self.assertFalse(result.actions)
            h.send(E.TICK, at=failed_at + expected)
        self.assertEqual(h.m.phase, Phase.NAVIGATING)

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
        self.assertEqual(h.m.failures["A"], 1)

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
        self.assertEqual(h.m.failures["A"], 1)
        h.send(E.REGISTRATION_RESULT, token, accepted=False)
        self.assertEqual(h.m.failures["A"], 1)

    def test_confirmation_timeout_enters_resume(self):
        h = Harness()
        h.navigate()
        h.confirm()
        h.send(E.TICK, at=h.m.operation_deadline)
        self.assertEqual(h.m.state, State.RESUME)
        self.assertEqual(h.m.failures["A"], 1)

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
        self.assertEqual(h.m.failures["A"], 1)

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
        self.assertNotIn("A", h.m.failures)
        h.send(E.CONFIRM_SUCCEEDED, old_confirm)
        h.recovered()
        self.assertEqual(h.m.state, State.RESUME)
        self.assertEqual(h.m.failures["A"], 1)
        h.send(E.SENSOR_RECOVERED)
        self.assertEqual(h.m.failures["A"], 1)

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
        h.send(E.SYSTEM_READY)
        for attempt in range(3):
            result = h.send(E.NO_GOAL, h.m.selection_token)
            if attempt < 2:
                self.assertEqual(result.state, State.EXPLORE)
                h.send(E.TICK, at=h.m.recheck_at)
                self.assertAction(h.last, A.SELECT_GOAL)
        self.assertTerminal(result, "exploration_exhausted_incomplete")

    def test_duplicate_no_goal_does_not_consume_recheck_budget(self):
        h = Harness()
        h.send(E.SYSTEM_READY)
        token = h.m.selection_token
        h.send(E.NO_GOAL, token)
        h.send(E.NO_GOAL, token)
        self.assertEqual(h.m.no_goal_count, 1)

    def test_budget_priority_in_every_active_state_and_cancel_phase(self):
        for desired in list(State)[:6] + [Phase.WAIT_CANCEL]:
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
                    h.send(E.SYSTEM_READY)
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
        self.assertEqual(h.m.failures[None], 1)
        result = h.send(E.REGISTERED_IDS, ids=[7, "exit-label", ("panel", 2), None])
        self.assertTerminal(result, "all_required_ids_registered", True)

    def test_transition_records_include_phase_actions_event_time_reason(self):
        h = Harness()
        h.navigate()
        h.confirm()
        self.assertEqual(len(h.m.history), 4)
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
        h.send(E.SYSTEM_READY)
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
        h.send(E.SYSTEM_READY)
        for index in range(3):
            h.send(E.NAV_FAILED, h.navigate(Goal(index)), at=h.at + 8)
        self.assertTerminal(h.send(E.TICK, at=31.), "persistent_stagnation")

    def test_selection_timeout_is_bounded_by_recovery(self):
        h = Harness()
        h.send(E.SYSTEM_READY)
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
        h.send(E.SYSTEM_READY)
        for index in range(6):
            h.send(E.GOAL_SELECTED, h.m.selection_token, goal=Goal(index))
            h.send(E.NAV_ARRIVED, h.m.nav_token)
            h.send(E.SWEEP_FAILED, h.m.operation_token, status=6, error=703)
            self.assertEqual((h.m.state, h.m.phase), (State.EXPLORE, Phase.SELECTING))
        self.assertEqual(h.m.recovery_count, 0)

    def test_failed_sweep_does_not_count_as_progress(self):
        h = Harness(config=replace(Config(), stagnation_timeout_s=30))
        h.send(E.SYSTEM_READY)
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
