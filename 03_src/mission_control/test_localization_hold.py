"""Map-frame changes during a sign stop, using only deterministic core events."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from sign_motion import SignAttempts
from state_machine import ActionKind as A, Event, EventKind as E, Phase, State
from strategies import BaselineStrategy, Goal, ProposedStrategy
from test_state_machine import Harness


class LocalizationHoldTests(unittest.TestCase):
    sign = dict(target_id="A", class_label="VALVE", position=(1., 0., .4),
                robot_pose=(0., 0., 0.))

    def confirm(self, h):
        h.send(E.CANDIDATE, **self.sign)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        h.send(E.TURN_SKIPPED, h.m.operation_token)
        self.assertEqual(h.m.state, State.CONFIRM)

    def test_jump_discards_confirmed_evidence_and_restores_navigation_for_either_policy(self):
        for policy in (BaselineStrategy(), ProposedStrategy()):
            with self.subTest(policy=type(policy).__name__):
                h = Harness(strategy=policy)
                h.navigate()
                self.confirm(h)
                old_token = h.m.operation_token
                batch = h.m.dispatch_many([Event(E.CONFIRM_SUCCEEDED, h.at, old_token, {"evidence": {}}),
                                           Event(E.LOCALIZATION_JUMP, h.at)])
                self.assertEqual([a.kind for a in batch.actions], [A.STOP, A.CANCEL_NAV])
                self.assertEqual(batch.records[0].reason, "localization_confirmation_aborted")
                self.assertIsNone(h.m.candidate)
                self.assertFalse(h.m.pending_registrations)
                self.assertFalse(h.m.attempts.entries)
                h.send(E.CANCEL_ACK, h.m.cancel_token)
                self.assertFalse(h.send(E.TICK).actions)
                self.assertEqual(h.m.state, State.LOCALIZATION_HOLD)
                h.send(E.LOCALIZATION_SETTLED)
                h.send(E.TICK)
                self.assertIsNotNone(h.action(A.VALIDATE_GOAL))
                h.resume()
                self.assertEqual(h.m.phase, Phase.NAVIGATING)
                self.assertNotEqual(h.m.nav_token, old_token)
                self.assertEqual(h.m.recovery_count, 0)
                self.confirm(h)
                self.assertEqual(h.m.sign_record.attempts, 1)

    def test_pending_sign_stop_reuses_in_flight_cancel_and_restarts_sweep(self):
        h = Harness()
        h.send(E.SYSTEM_READY)
        h.send(E.CANDIDATE, **self.sign)
        barrier = h.m.cancel_token
        batch = h.m.dispatch_many([Event(E.CANCEL_ACK, h.at, barrier), Event(E.LOCALIZATION_JUMP, h.at)])
        self.assertFalse(batch.actions)
        self.assertIsNone(h.m.candidate)
        self.assertIsNone(h.m.cancel_token)
        self.assertFalse(h.m.attempts.entries)
        h.send(E.LOCALIZATION_SETTLED)
        self.assertEqual([a.kind for a in h.send(E.TICK).actions], [A.STOP, A.START_SWEEP])

    def test_turn_cancel_must_be_acknowledged_even_after_settling(self):
        h = Harness()
        h.navigate()
        h.send(E.CANDIDATE, **self.sign)
        h.send(E.CANCEL_ACK, h.m.cancel_token)
        turn = h.m.operation_token
        h.send(E.LOCALIZATION_JUMP)
        stop = h.m.cancel_token
        h.send(E.LOCALIZATION_SETTLED)
        self.assertFalse(h.send(E.TURN_DONE, turn).actions)
        self.assertFalse(h.send(E.TICK).actions)
        self.assertEqual(h.m.cancel_token, stop)
        self.assertIn(A.VALIDATE_GOAL, [a.kind for a in h.send(E.CANCEL_ACK, stop).actions])
        self.assertFalse(h.m.attempts.entries)

    def test_abort_retry_keeps_only_previously_failed_window(self):
        h = Harness()
        h.navigate()
        self.confirm(h)
        entry = h.m.sign_record
        h.send(E.CONFIRM_FAILED, h.m.operation_token)
        old = (entry.position, entry.start_pose, entry.failed_pose, entry.failed_at)
        self.assertEqual(h.m.turn_mode, "retry")
        h.send(E.TURN_DONE, h.m.operation_token)
        h.send(E.CANCEL_ACK, h.m.cancel_token, robot_pose=(1., 1., 1.))
        self.assertEqual((h.m.state, entry.attempts), (State.CONFIRM, 2))
        h.send(E.LOCALIZATION_JUMP)
        self.assertIs(h.m.attempts.entries[entry.key], entry)
        self.assertEqual(entry.attempts, 1)
        self.assertEqual((entry.position, entry.start_pose, entry.failed_pose, entry.failed_at), old)

    def test_candidate_and_revisit_are_rejected_while_ordinary_navigation_continues(self):
        h = Harness()
        token = h.navigate(Goal("again", SimpleNamespace(kind="revisit")))
        h.send(E.LOCALIZATION_JUMP)
        self.assertFalse(h.last.actions)
        self.assertEqual(h.send(E.CANDIDATE, **self.sign).records[0].reason, "localization_unstable")
        arrived = h.send(E.NAV_ARRIVED, token, **self.sign)
        self.assertEqual(arrived.records[0].reason, "localization_unstable")
        self.assertEqual([a.kind for a in arrived.actions], [A.SELECT_GOAL])
        self.assertFalse(h.m.attempts.entries)
        h.send(E.LOCALIZATION_SETTLED)
        self.assertIn(A.CANCEL_NAV, [a.kind for a in h.send(E.CANDIDATE, **self.sign).actions])

    def test_cancel_failure_during_guard_uses_normal_health_recovery_and_still_waits(self):
        h = Harness()
        h.navigate()
        self.confirm(h)
        h.send(E.LOCALIZATION_JUMP)
        h.send(E.CANCEL_FAILED, h.m.cancel_token)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        h.recovered()
        self.assertEqual(h.m.state, State.LOCALIZATION_HOLD)
        self.assertFalse(h.m.attempts.entries)
        h.send(E.LOCALIZATION_SETTLED)
        self.assertIn(A.VALIDATE_GOAL, [a.kind for a in h.send(E.TICK).actions])

    def test_reframe_preserves_attempt_identity_and_updates_delayed_failure_pose(self):
        h = Harness()
        h.navigate()
        self.confirm(h)
        entry = h.m.sign_record
        h.send(E.SENSOR_STALE)
        transform = Mock()
        transform.position.side_effect = lambda p: (2.-p[1], 1.+p[0], p[2])
        transform.pose.side_effect = lambda p: (2.-p[1], 1.+p[0], 1.57+p[2])
        h.m.reframe_sign_memory(transform)
        h.recovered()
        self.assertIs(entry, h.m.attempts.entries[entry.key])
        self.assertEqual(entry.position, (2., 2., .4))
        self.assertEqual(entry.start_pose, (2., 1., 1.57))
        self.assertEqual(entry.failed_pose, (2., 1., 1.57))
        h.m.attempts.reframe(transform)
        self.assertEqual(entry.failed_pose, (1., 3., 3.14))
        self.assertEqual(entry.attempts, 1)
        self.assertIs(h.m.attempts.pending_revisit(), entry)

    def test_health_relapse_does_not_lose_jump_recovery_stop_receipt(self):
        h = Harness()
        h.navigate()
        self.confirm(h)
        h.send(E.LOCALIZATION_JUMP)
        h.send(E.SENSOR_STALE)
        stop = h.m.cancel_token
        h.send(E.SENSOR_RECOVERED)
        batch = h.m.dispatch_many([Event(E.CANCEL_ACK, h.at, stop), Event(E.SENSOR_STALE, h.at)])
        self.assertFalse(batch.actions)
        self.assertEqual(h.m.state, State.HALT_RECOVER)
        self.assertTrue(h.m.recovery_cancelled)
        self.assertFalse(h.m.recovery_healthy)
        h.send(E.LOCALIZATION_SETTLED)
        self.assertIn(A.VALIDATE_GOAL, [a.kind for a in h.send(E.SENSOR_RECOVERED).actions])

    def test_reframe_tolerates_missing_positions_for_id_only_observations(self):
        attempts = SignAttempts()
        entry = attempts.start("EXIT", None, None, 1., fallback_id="exit")
        transform = Mock()
        attempts.reframe(transform)
        self.assertFalse(transform.mock_calls)
        self.assertIs(attempts.match("EXIT", None, "exit"), entry)
