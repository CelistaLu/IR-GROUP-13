"""Deterministic event -> state/actions core. See README for adapter contracts."""
from dataclasses import dataclass, field, replace
from enum import Enum
import math
from typing import Any, Hashable, Mapping

try:
    from .sign_motion import SignAttempt, SignAttempts
    from .strategies import BaselineStrategy, Decision, Goal, ReassessmentContext
except ImportError:  # unittest discovery with this directory as the start path
    from sign_motion import SignAttempt, SignAttempts
    from strategies import BaselineStrategy, Decision, Goal, ReassessmentContext


class State(str, Enum):
    INIT = "INIT"
    EXPLORE = "EXPLORE"
    VIEWPOINT_SWEEP = "VIEWPOINT_SWEEP"
    TURNING = "TURNING"
    CONFIRM = "CONFIRM"
    LOCALIZATION_HOLD = "LOCALIZATION_HOLD"
    RESUME = "RESUME"
    HALT_RECOVER = "HALT_RECOVER"
    COMPLETED = "COMPLETED"
    TERMINATED = "TERMINATED"


class Phase(str, Enum):
    SELECTING = "SELECTING"
    NAVIGATING = "NAVIGATING"
    WAIT_CANCEL = "WAIT_CANCEL"


class EventKind(str, Enum):
    SYSTEM_READY = "SYSTEM_READY"
    GOAL_SELECTED = "GOAL_SELECTED"
    NO_GOAL = "NO_GOAL"
    SELECT_MORE = "SELECT_MORE"
    NAV_ARRIVED = "NAV_ARRIVED"
    NAV_FAILED = "NAV_FAILED"
    NAV_TIMEOUT = "NAV_TIMEOUT"
    CANCEL_ACK = "CANCEL_ACK"
    CANCEL_FAILED = "CANCEL_FAILED"
    SWEEP_DONE = "SWEEP_DONE"
    # The rotation action ended without completing (refused, aborted, e.g.
    # "collision ahead"). Ordinary exploration outcome, not a sensor fault.
    SWEEP_FAILED = "SWEEP_FAILED"
    TURN_DONE = "TURN_DONE"
    TURN_FAILED = "TURN_FAILED"
    TURN_SKIPPED = "TURN_SKIPPED"
    CANDIDATE = "CANDIDATE"
    CONFIRM_SUCCEEDED = "CONFIRM_SUCCEEDED"
    CONFIRM_FAILED = "CONFIRM_FAILED"
    CONFIRM_TIMEOUT = "CONFIRM_TIMEOUT"
    LOCALIZATION_JUMP = "LOCALIZATION_JUMP"
    LOCALIZATION_SETTLED = "LOCALIZATION_SETTLED"
    SENSOR_STALE = "SENSOR_STALE"
    SENSOR_RECOVERED = "SENSOR_RECOVERED"
    BUDGET_EXHAUSTED = "BUDGET_EXHAUSTED"
    FATAL = "FATAL"
    TICK = "TICK"
    # Required acknowledgements: confirmation != accepted registration.
    REGISTRATION_RESULT = "REGISTRATION_RESULT"
    REGISTERED_IDS = "REGISTERED_IDS"
    GOAL_VALIDATED = "GOAL_VALIDATED"


class ActionKind(str, Enum):
    SELECT_GOAL = "SELECT_GOAL"
    SEND_NAV = "SEND_NAV"
    CANCEL_NAV = "CANCEL_NAV"
    START_SWEEP = "START_SWEEP"
    START_TURN = "START_TURN"
    FINISH_WALL_VIEW = "FINISH_WALL_VIEW"
    START_CONFIRM = "START_CONFIRM"
    STORE_PROVISIONAL = "STORE_PROVISIONAL"
    DISCARD_PROVISIONAL = "DISCARD_PROVISIONAL"
    SUBMIT_REGISTRATION = "SUBMIT_REGISTRATION"
    STOP = "STOP"
    SAVE_RESULT = "SAVE_RESULT"
    VALIDATE_GOAL = "VALIDATE_GOAL"


@dataclass(frozen=True)
class Config:
    mission_budget_s: float = 600.
    navigation_timeout_s: float = 60.
    cancel_timeout_s: float = 5.
    sweep_timeout_s: float = 20.
    turn_timeout_s: float = 12.
    confirmation_timeout_s: float = 10.
    confirmation_retries: int = 1  # Extra confirmation windows at one stop.
    # Total recovery episodes for one run. Ordinary navigation failures and
    # navigation timeouts do not enter recovery and do not consume this.
    recovery_limit: int = 3
    recovery_timeout_s: float = 20.
    goal_validation_timeout_s: float = 5.
    registration_timeout_s: float = 5.
    selection_timeout_s: float = 10.
    no_goal_rechecks: int = 3  # Extra checks after the first NO_GOAL.
    no_goal_recheck_interval_s: float = 2.
    # Time without progress (arrival, finished sweep, accepted registration).
    # Time stopped for a sign (stop, turn, confirm) is not counted: see _stalled.
    stagnation_timeout_s: float = 120.
    minimum_hold_s: float = 5.
    reassess_interval_s: float = 1.

    def __post_init__(self):
        counts = {"confirmation_retries", "recovery_limit", "no_goal_rechecks"}
        for name, value in vars(self).items():
            if name in counts:
                if type(value) is not int or value < 0:
                    raise ValueError(f"{name} must be a nonnegative integer")
            elif (type(value) not in (int, float) or not math.isfinite(value)
                  or value <= 0):
                raise ValueError(f"{name} must be finite and positive")


@dataclass(frozen=True)
class Event:
    kind: EventKind
    at: float
    token: int | None = None
    data: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Action:
    kind: ActionKind
    token: int | None = None
    data: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Transition:
    at: float
    old_state: State
    old_phase: Phase | None
    event: EventKind
    new_state: State
    new_phase: Phase | None
    actions: tuple[Action, ...]
    reason: str


@dataclass(frozen=True)
class Step:
    state: State
    phase: Phase | None
    actions: tuple[Action, ...]
    records: tuple[Transition, ...]


PRIORITY = {
    EventKind.BUDGET_EXHAUSTED: 0, EventKind.FATAL: 0,
    EventKind.LOCALIZATION_JUMP: .5, EventKind.LOCALIZATION_SETTLED: .5,
    EventKind.SENSOR_STALE: 1,
    EventKind.REGISTRATION_RESULT: 2, EventKind.REGISTERED_IDS: 2,
    EventKind.CANDIDATE: 3,
    EventKind.TICK: 5,
}
TERMINAL = {State.COMPLETED, State.TERMINATED}


@dataclass
class ProvisionalConfirmation:
    entry: SignAttempt
    evidence: Mapping
    confirm_distance_m: float


class MissionMachine:
    def __init__(self, required_ids, config=None, strategy=None, *, start_time=0., attempts=None):
        ids = tuple(required_ids)
        if not ids or len(frozenset(ids)) != len(ids):
            raise ValueError("required_ids must be nonempty, hashable and unique")
        self._check_time(start_time)
        self.required_ids = ids  # Preserve input order; never sort heterogeneous IDs.
        self.registered_ids = set()
        self.config = config or Config()
        self.attempts = attempts if attempts is not None else SignAttempts()
        self.strategy = strategy or BaselineStrategy()
        self.state = State.INIT
        self.phase = None
        self.now = self.start_time = self.last_progress = float(start_time)
        self.sign_stop_s = 0.  # Total time stopped for signs, left out of stagnation.
        self._sign_since = None  # Start of the current sign stop, if any.
        self.history = []
        self.goal = self.saved_goal = None
        self._switched_goal = None
        self.effective_switches = 0
        self.nav_token = self.operation_token = None
        self.goal_started_at = self.last_reassessment = self.now
        self.operation_deadline = None
        self.cancel_token = self.cancel_deadline = self.cancel_purpose = None
        self.replacement = self.candidate = None
        self.failed_goal = None
        self.sweep_interrupted = False
        self.wall_failure = None
        self.selection_token = self.validation_token = None
        self.selection_deadline = self.validation_deadline = None
        self.recheck_at = None
        self.no_goal_count = 0
        self.sign_record = None
        self._previous_attempt = None
        self.localization_unstable = False
        self.sign_position = None
        self.robot_pose = None
        self.stop_retries = 0
        self.turn_mode = None
        self.registration_records = {}
        self.pending_registrations = {}
        self.provisional = {}
        self.recovery_count = 0
        self.recovery_source = None
        self.recovery_deadline = None
        self.recovery_healthy = self.recovery_cancelled = False
        self.recovery_failed_candidate = None
        self._serial = 0
        self._actions = []

    @staticmethod
    def _check_time(value):
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError("event time must be finite and nonnegative")

    @property
    def complete(self):
        return set(self.required_ids) <= self.registered_ids

    @property
    def goal_from_switch(self):
        return (self._switched_goal is not None and self.goal is not None
                and self.goal.goal_id == self._switched_goal.goal_id)

    def _token(self):
        self._serial += 1
        return self._serial

    def _emit(self, kind, token=None, **data):
        self._actions.append(Action(kind, token, data))

    def _state(self, state, phase=None):
        self.state, self.phase = state, phase

    def dispatch(self, event):
        return self.dispatch_many([event])

    def dispatch_many(self, events):
        """Atomic simultaneous batch; execute returned actions only after this call.

        Stable priority order. A handled event blocks lower priority *control*
        events in this batch. Registration facts are still retained when sensors
        take precedence; completion is reconsidered on the next input.
        """
        events = tuple(events)
        if not events:
            return Step(self.state, self.phase, (), ())
        # Terminal state ignores every later input, including late timestamps.
        if self.state in TERMINAL:
            return Step(self.state, self.phase, (), ())
        for e in events:
            if not isinstance(e.kind, EventKind):
                raise TypeError("kind must be an EventKind")
            self._check_time(e.at)
            if e.at != events[0].at or e.at < self.now:
                raise ValueError("a batch needs one timestamp, >= previous time")
        self.now = float(events[0].at)
        for event in events:
            if "robot_pose" in event.data:
                self.robot_pose = event.data["robot_pose"]
        records, actions = [], []
        barrier = None
        for e in sorted(events, key=lambda x: PRIORITY.get(x.kind, 4)):
            old, old_phase = self.state, self.phase
            self._actions = []
            rank = PRIORITY.get(e.kind, 4)
            if self.state in TERMINAL:
                reason = "terminal_ignored"
            elif barrier is not None and rank > barrier:
                if e.kind in (EventKind.REGISTRATION_RESULT, EventKind.REGISTERED_IDS):
                    self._registration(e)
                    reason = "registration_fact_retained_completion_deferred"
                elif (e.kind in (EventKind.CANCEL_ACK, EventKind.CANCEL_FAILED)
                      and self.state == State.HALT_RECOVER and self.recovery_source[0] == State.LOCALIZATION_HOLD
                      and e.token is not None and e.token == self.cancel_token):
                    # A second sensor-stale edge can coincide with the only
                    # receipt for our verified stop. Health is checked by _restore.
                    reason = self._handle(e)
                else:
                    reason = "suppressed_by_higher_priority"
            elif self.now - self.start_time >= self.config.mission_budget_s:
                reason = self._end(False, "time_budget")
            elif e.kind in (EventKind.BUDGET_EXHAUSTED, EventKind.FATAL):
                reason = self._end(False, "time_budget" if e.kind == EventKind.BUDGET_EXHAUSTED
                                   else "unrecoverable_fault")
            elif e.kind == EventKind.SENSOR_STALE:
                reason = self._halt("sensor_or_tf_stale")
            else:
                changed_fact = self._registration(e)
                if self.complete:
                    reason = self._end(True, "all_required_ids_registered")
                elif changed_fact:
                    reason = "registration_updated"
                else:
                    reason = self._handle(e)
            record = Transition(self.now, old, old_phase, e.kind, self.state,
                                self.phase, tuple(self._actions), reason)
            records.append(record)
            actions.extend(self._actions)
            self._track_sign_stop()
            # A jump invalidates obsolete sign tokens itself. Keep concurrent
            # cancellation receipts and independent health/navigation events.
            if e.kind != EventKind.LOCALIZATION_JUMP and (
                    self.state != old or self.phase != old_phase
                    or any(a.kind != ActionKind.DISCARD_PROVISIONAL for a in self._actions)
                    or e.kind == EventKind.SENSOR_STALE):
                barrier = rank if barrier is None else min(barrier, rank)
        self.history.extend(records)
        return Step(self.state, self.phase, tuple(actions), tuple(records))

    def _in_sign_stop(self):
        """Stopping for, turning to or confirming a sign (a wall-arc start turn is not one)."""
        return (self.cancel_purpose in ("align", "confirm") or self.state == State.CONFIRM
                or (self.state == State.TURNING and self.turn_mode != "wall_start"))

    def _track_sign_stop(self):
        """Leave time stopped for a sign out of the stagnation clock.

        Stagnation means no exploration progress; a stubborn sign alone can take
        8 confirmation stops (4 near, 4 far) of about 10 s each. Each stop is
        still bounded by the attempt budgets and the run by the mission budget.
        """
        stopped = self.state not in TERMINAL and self._in_sign_stop()
        if stopped and self._sign_since is None:
            self._sign_since = self.now
        elif not stopped and self._sign_since is not None:
            self.sign_stop_s += self.now - self._sign_since
            # Progress during the stop restarts the clock from that moment.
            self.last_progress += self.now - max(self._sign_since, self.last_progress)
            self._sign_since = None

    def _stalled(self):
        idle = self.now - self.last_progress
        if self._sign_since is not None:
            idle -= self.now - max(self._sign_since, self.last_progress)
        return idle >= self.config.stagnation_timeout_s

    def _end(self, success, reason):
        if self.nav_token is not None or self.cancel_token is not None:
            self._emit(ActionKind.CANCEL_NAV, self._token(), nav_token=self.nav_token)
        self._emit(ActionKind.STOP)
        self._state(State.COMPLETED if success else State.TERMINATED)
        # The register executes these synchronously, before snapshotting results.
        # Fallback does not change the reason exploration actually ended.
        for target_id, held in self.provisional.items():
            self._emit(ActionKind.SUBMIT_REGISTRATION, self._token(), target_id=target_id,
                       evidence=held.evidence, confirm_source="far_fallback",
                       confirm_distance_m=held.confirm_distance_m)
        self._emit(ActionKind.SAVE_RESULT, completed=success, reason=reason,
                   registered_ids=tuple(i for i in self.required_ids if i in self.registered_ids),
                   missing_ids=tuple(i for i in self.required_ids if i not in self.registered_ids))
        return reason

    def _discard_provisional(self, target_id):
        held = self.provisional.pop(target_id, None)
        if held is not None:
            self.attempts.registered(held.entry)
            self._emit(ActionKind.DISCARD_PROVISIONAL, target_id=target_id)

    def _registration(self, e):
        if e.kind == EventKind.REGISTERED_IDS:
            ids = set(e.data.get("ids", ()))
            for target_id in tuple(self.provisional):
                if target_id in ids:
                    self._discard_provisional(target_id)
            self.registered_ids.update(ids.intersection(self.required_ids))
            return True
        if e.kind == EventKind.REGISTRATION_RESULT and e.token in self.pending_registrations:
            if type(e.data.get("accepted")) is not bool:
                raise ValueError("registration accepted must be bool")
            candidate, deadline = self.pending_registrations.pop(e.token)
            entry = self.registration_records.pop(e.token)
            if e.data["accepted"]:
                self.registered_ids.add(candidate)
                self.attempts.registered(entry)
                self._discard_provisional(candidate)
                self.last_progress = self.now
            else:
                self.attempts.fail(entry, self.robot_pose, self.now)
            return True
        return False

    def _select(self, failed_goal=None):
        self._state(State.EXPLORE, Phase.SELECTING)
        self.goal = self._switched_goal = None
        self.sweep_interrupted = False
        self.nav_token = self.operation_token = None
        self.selection_token = self._token()
        self.selection_deadline = self.now + self.config.selection_timeout_s
        self.recheck_at = None
        if failed_goal is None:
            self._emit(ActionKind.SELECT_GOAL, self.selection_token)
        else:  # Lets the adapter defer the goal that just failed.
            self._emit(ActionKind.SELECT_GOAL, self.selection_token, failed_goal=failed_goal)

    def _navigate(self, goal):
        self._state(State.EXPLORE, Phase.NAVIGATING)
        self.goal = goal
        self.nav_token = self._token()
        self.selection_token = self.validation_token = None
        self.goal_started_at = self.last_reassessment = self.now
        self._emit(ActionKind.SEND_NAV, self.nav_token, goal=goal)

    def _sweep(self):
        self._state(State.VIEWPOINT_SWEEP)
        self.nav_token = None
        self.sweep_interrupted = False
        self.operation_token = self._token()
        self.operation_deadline = self.now + self.config.sweep_timeout_s
        self._emit(ActionKind.START_SWEEP, self.operation_token, goal=self.goal,
                   deadline=self.operation_deadline)

    def _wall_goal(self):
        return self.goal is not None and getattr(self.goal.data, "kind", None) == "wall_view"

    def _restart_sweep(self):
        if self._wall_goal():
            self.sweep_interrupted = True
            self._turn("wall_start")
        else:
            self._sweep()

    def _finish_sweep(self, swept, reason):
        if self._wall_goal():
            self._emit(ActionKind.FINISH_WALL_VIEW, goal=self.goal, swept=swept, reason=reason)
        self.wall_failure = None
        self._select()

    def _stop_failed_wall(self, reason):
        # Preserve the outcome if the cancel barrier itself needs recovery.
        self.wall_failure = reason
        self._cancel("skip_wall")

    def _cancel(self, purpose):
        self.cancel_purpose = purpose
        self.cancel_token = self._token()
        self.cancel_deadline = self.now + self.config.cancel_timeout_s
        self.operation_token = None  # Late sweep/confirmation completion is invalid.
        if self.state == State.EXPLORE:
            self.phase = Phase.WAIT_CANCEL
        self._emit(ActionKind.STOP)
        self._emit(ActionKind.CANCEL_NAV, self.cancel_token, nav_token=self.nav_token)

    def _clear_cancel(self):
        self.cancel_token = self.cancel_deadline = self.cancel_purpose = None
        self.nav_token = None

    def _candidate(self, data, revisit=False):
        if self.localization_unstable:
            return "localization_unstable"
        candidate = data["target_id"]
        if candidate not in self.required_ids:
            return "not_required"
        if candidate in self.registered_ids:
            return "already_registered"
        label = data.get("class_label", candidate)
        position = data.get("position")
        # Legacy ID-only callers may use any hashable ID, including None.
        fallback = data.get("fallback_id", candidate if candidate is not None else (None,))
        entry = self.attempts.match(label, position, fallback_id=fallback)
        held = self.provisional.get(candidate)
        if (held is not None and held.entry is not entry) or (
                entry is not None and entry.provisional and held is None):
            return "provisional_slot_mismatch"
        if any(candidate == item[0] for item in self.pending_registrations.values()) or (
                entry is not None and any(record is entry for record in self.registration_records.values())):
            return "registration_pending"
        if revisit:
            if (entry is None or not self.attempts.can_attempt(entry, self.robot_pose, position)
                    or (entry.provisional and self.robot_pose is None)):
                return "revisit_entry_unavailable"
        else:
            reason = self.attempts.trigger_reason(entry, self.robot_pose, self.now, position)
            if reason:
                return reason
        self.saved_goal = None if revisit else self.goal
        self.sweep_interrupted = self.state == State.VIEWPOINT_SWEEP
        self.sign_label, self.sign_position, self.sign_record = label, position, entry
        self.sign_fallback = fallback
        self.candidate = candidate
        self.stop_retries = 0
        self.turn_mode = "align"
        self.selection_token = None
        self._cancel("align")
        return "revisit_waiting_for_stop" if revisit else "candidate_waiting_for_cancel"

    def _turn(self, mode):
        self._state(State.TURNING)
        self.turn_mode = mode
        self.operation_token = self._token()
        self.operation_deadline = self.now + self.config.turn_timeout_s
        if mode == "wall_start":
            self._emit(ActionKind.START_TURN, self.operation_token, mode=mode,
                       goal=self.goal, deadline=self.operation_deadline)
        else:
            self._emit(ActionKind.START_TURN, self.operation_token, mode=mode,
                       target_id=self.candidate, position=self.sign_position,
                       class_label=self.sign_label, deadline=self.operation_deadline)

    def _confirm(self):
        # Recheck the stopped pose: braking or turning can take a near trigger
        # outside the near range, even on arrival at a planned revisit.
        if (not self.attempts.can_attempt(self.sign_record, self.robot_pose, self.sign_position)
                or (self.sign_record is not None and self.sign_record.provisional and self.robot_pose is None)):
            self.candidate = self.sign_record = None
            self._resume()
            return False
        self._state(State.CONFIRM)
        self.operation_token = self._token()
        self.operation_deadline = self.now + self.config.confirmation_timeout_s
        self._previous_attempt = ((self.sign_record.position, self.sign_record.start_pose)
                                  if self.sign_record is not None else None)
        self.sign_record = self.attempts.start(self.sign_label, self.sign_position,
                                               self.robot_pose, self.now, fallback_id=self.sign_fallback)
        self._emit(ActionKind.START_CONFIRM, self.operation_token,
                   target_id=self.candidate, position=self.sign_position, class_label=self.sign_label,
                   mode=self.turn_mode, attempt=self.sign_record.attempts, far=self.sign_record.last_far,
                   far_attempts=self.sign_record.far_attempts,
                   deadline=self.operation_deadline)
        return True

    def _resume(self):
        if self.sweep_interrupted:
            # The robot still stands on the viewpoint: finish the camera sweep
            # instead of asking whether the (map-based) goal is still worthwhile.
            self.saved_goal = self.validation_token = self.selection_token = None
            self._emit(ActionKind.STOP)
            self._restart_sweep()
            return
        self._state(State.RESUME)
        self.operation_token = self.selection_token = None
        self._emit(ActionKind.STOP)
        self.validation_token = None
        if self.saved_goal is not None:
            self._validate(self.saved_goal)

    def _validate(self, goal):
        self.validation_token = self._token()
        self.validation_deadline = self.now + self.config.goal_validation_timeout_s
        self._emit(ActionKind.VALIDATE_GOAL, self.validation_token, goal=goal)

    def _confirmation_done(self, success, evidence=None):
        self._previous_attempt = None
        entry = self.sign_record
        position = self.sign_position if self.sign_position is not None else entry.position
        if success and entry.start_pose is not None and position is not None:
            distance = math.dist(entry.start_pose[:2], position[:2])
        else:
            distance = None
        provisional = success and entry.last_far
        if provisional:
            self.attempts.store_provisional(entry, evidence["position"])
            self.provisional[self.candidate] = ProvisionalConfirmation(entry, evidence, distance)
            self._emit(ActionKind.STORE_PROVISIONAL, target_id=self.candidate, evidence=evidence,
                       confirm_distance_m=distance)
        elif success:
            token = self._token()
            self.pending_registrations[token] = (
                self.candidate, self.now + self.config.registration_timeout_s)
            self.registration_records[token] = self.sign_record
            self._emit(ActionKind.SUBMIT_REGISTRATION, token,
                       target_id=self.candidate, evidence=evidence, confirm_source="near",
                       confirm_distance_m=distance)
        else:
            self.attempts.fail(self.sign_record, self.robot_pose, self.now)
            if (self.sign_position is not None and self.stop_retries < self.config.confirmation_retries
                    and self.attempts.can_attempt(self.sign_record, self.robot_pose, self.sign_position)):
                self.stop_retries += 1
                self._turn("retry")
                return "confirmation_failed_try_offset"
        self.candidate = self.sign_record = None
        self._resume()
        if provisional:
            return "far_confirmation_stored"
        return "confirmation_succeeded" if success else "confirmation_failed"

    def _localization_jump(self):
        self.localization_unstable = True
        if not self._in_sign_stop():
            return "localization_jump"
        if self.state == State.CONFIRM:
            self.attempts.undo_start(self.sign_record, self._previous_attempt)
        self._previous_attempt = self.candidate = self.sign_record = self.sign_position = None
        self._state(State.LOCALIZATION_HOLD)
        if self.cancel_token is None:
            self._cancel("localization")
        else:
            # The original stop is already in flight; accept its existing receipt.
            self.cancel_purpose = "localization"
        return "localization_confirmation_aborted"

    def reframe_sign_memory(self, transform):
        self.attempts.reframe(transform)
        for held in self.provisional.values():
            # A later fallback is registered in the current map coordinates.
            # Leave the original event and its image/time history intact.
            held.evidence = dict(held.evidence, position=transform.position(held.evidence["position"]))
        if self.recovery_failed_candidate is not None:
            candidate, pose, failed_at = self.recovery_failed_candidate
            if pose is not None:
                self.recovery_failed_candidate = candidate, transform.pose(pose), failed_at

    def _halt(self, reason):
        if self.state == State.HALT_RECOVER:
            self.recovery_healthy = False
            self.validation_token = None
            return "recovery_already_in_progress"
        self.recovery_count += 1
        if self.recovery_count > self.config.recovery_limit:
            return self._end(False, "recovery_limit")
        self.recovery_source = (self.state, self.phase, self.goal)
        self.recovery_failed_candidate = (
            (self.candidate, self.robot_pose, self.now) if self.state == State.CONFIRM else None)
        self.candidate = self.replacement = None
        self.selection_token = self.validation_token = None
        self._state(State.HALT_RECOVER)
        self.recovery_deadline = self.now + self.config.recovery_timeout_s
        self.recovery_healthy = self.recovery_cancelled = False
        self._cancel("recover")
        return reason

    def _restore(self):
        if not (self.recovery_healthy and self.recovery_cancelled):
            return "recovery_waiting_for_health_and_cancel"
        source, phase, goal = self.recovery_source
        if self.wall_failure is not None:
            self._finish_sweep(False, self.wall_failure)
        elif source == State.LOCALIZATION_HOLD:
            self._state(State.LOCALIZATION_HOLD)
            if not self.localization_unstable:
                self._resume()
        elif source in (State.CONFIRM, State.TURNING):
            if self.recovery_failed_candidate is not None:
                _, pose, failed_at = self.recovery_failed_candidate
                self.attempts.fail(self.sign_record, pose, failed_at)
                self.recovery_failed_candidate = None
            self.sign_record = None
            self._resume()
        elif source == State.VIEWPOINT_SWEEP:
            self._restart_sweep()
        elif source == State.INIT:
            self._state(State.INIT)
        elif source == State.RESUME or phase == Phase.WAIT_CANCEL:
            self._resume()
        elif phase == Phase.NAVIGATING and goal is not None:
            if self.validation_token is None:
                self._validate(goal)
            return "recovery_waiting_for_goal_validity"
        else:
            self._select()
        return "recovered"

    def _handle(self, e):
        k = e.kind
        if k == EventKind.LOCALIZATION_JUMP:
            return self._localization_jump()
        if k == EventKind.LOCALIZATION_SETTLED:
            self.localization_unstable = False
            # TICK or the stop receipt resumes the mission after any higher
            # priority sensor fault in this batch has also been processed.
            return "localization_settled"
        if k == EventKind.TICK:
            return self._tick(e)
        if k == EventKind.SYSTEM_READY and self.state == State.INIT:
            self.last_progress = self.now
            self._sweep()
            return "startup_sweep"
        if k == EventKind.CANDIDATE and self.state in (State.EXPLORE, State.VIEWPOINT_SWEEP):
            if self.cancel_token is not None:
                return "cancellation_in_progress"
            return self._candidate(e.data)
        if k in (EventKind.CANCEL_ACK, EventKind.CANCEL_FAILED):
            if e.token is None or e.token != self.cancel_token:
                return "stale_cancel_result"
            if k == EventKind.CANCEL_FAILED or self.now >= self.cancel_deadline:
                if self.state == State.HALT_RECOVER:
                    return self._end(False, "unrecoverable_cancel_failure")
                return self._halt("cancel_not_acknowledged")
            purpose = self.cancel_purpose
            self._clear_cancel()
            if purpose == "align" and self.sign_position is not None:
                self._turn("align")
            elif purpose in ("align", "confirm"):
                if not self._confirm():
                    return "confirmation_range_unavailable"
            elif purpose == "localization":
                if not self.localization_unstable:
                    self._resume()
            elif purpose == "wall_sweep":
                self._sweep()
            elif purpose == "skip_wall":
                self._finish_sweep(False, self.wall_failure)
            elif purpose == "switch":
                goal, self.replacement = self.replacement, None
                self._navigate(goal)
                self._switched_goal = goal
                self.effective_switches += 1
                return "strategy_switch_applied"
            elif purpose == "reselect":
                failed, self.failed_goal = self.failed_goal, None
                self._select(failed)
            else:
                self.recovery_cancelled = True
                return self._restore()
            return "cancel_acknowledged"
        if self.state == State.HALT_RECOVER:
            if self.now >= self.recovery_deadline:
                return self._end(False, "recovery_timeout")
            if k == EventKind.SENSOR_RECOVERED:
                self.recovery_healthy = True
                return self._restore()
            if k == EventKind.GOAL_VALIDATED:
                return self._goal_validated(e, recovering=True)
            return "halted_event_ignored"
        if self.cancel_token is not None:
            return "waiting_for_cancel"
        if self.state == State.EXPLORE:
            if self.phase == Phase.SELECTING and e.token is not None and e.token == self.selection_token:
                if k == EventKind.SELECT_MORE:
                    # A planner receipt can suppress TICK in this same batch.
                    if self._stalled():
                        return self._end(False, "persistent_stagnation")
                    self._select()
                    return "remaining_candidates"
                if k == EventKind.GOAL_SELECTED:
                    if self.now >= self.selection_deadline:
                        return self._halt("selection_timeout")
                    goal = e.data["goal"]
                    if not isinstance(goal, Goal):
                        raise TypeError("selected goal must be a Goal")
                    self.no_goal_count = 0
                    self._navigate(goal)
                    return "goal_selected"
                if k == EventKind.NO_GOAL:
                    self.selection_token = None
                    self.no_goal_count += 1
                    if self.no_goal_count > self.config.no_goal_rechecks:
                        return self._end(False, "exploration_exhausted_incomplete")
                    self.recheck_at = self.now + self.config.no_goal_recheck_interval_s
                    return "no_goal_waiting_for_recheck"
            if self.phase == Phase.NAVIGATING and e.token is not None and e.token == self.nav_token:
                if k == EventKind.NAV_ARRIVED:
                    if self.now - self.goal_started_at >= self.config.navigation_timeout_s:
                        return self._navigation_failed("navigation_timeout", active=False)
                    self._switched_goal = None
                    self.last_progress = self.now
                    if getattr(self.goal.data, "kind", None) == "revisit":
                        reason = "revisit_slot_unavailable"
                        if "target_id" in e.data:
                            reason = self._candidate(e.data, revisit=True)
                        if self.cancel_token is None:
                            self._select()
                        return reason
                    # A wall arc must start at its planned heading: Nav2 only
                    # guarantees the arrival heading to about 14 deg, and any
                    # missed target wall is abandoned after the arc.
                    self._restart_sweep()
                    return "navigation_arrived"
                if k in (EventKind.NAV_FAILED, EventKind.NAV_TIMEOUT):
                    return self._navigation_failed(k.value.lower(),
                                                   active=k == EventKind.NAV_TIMEOUT)
        if (self.state == State.VIEWPOINT_SWEEP and e.token is not None
                and e.token == self.operation_token):
            # The rotation action has already ended in both cases, so no cancel
            # barrier is needed and no recovery episode is used. A failed sweep
            # is never repeated at the same viewpoint: it would fail again.
            if k == EventKind.SWEEP_DONE:
                self.last_progress = self.now
                self._finish_sweep(True, "sweep_done")
                return ("sweep_done" if self.now < self.operation_deadline
                        else "sweep_done_after_deadline")
            if k == EventKind.SWEEP_FAILED:
                self._finish_sweep(False, "sweep_failed")
                return "sweep_failed_skipped"
        if self.state == State.TURNING and e.token is not None and e.token == self.operation_token:
            if self.turn_mode == "wall_start" and k in (
                    EventKind.TURN_SKIPPED, EventKind.TURN_DONE, EventKind.TURN_FAILED):
                if k == EventKind.TURN_FAILED or self.now >= self.operation_deadline:
                    self._stop_failed_wall("wall_start_failed" if k == EventKind.TURN_FAILED else "wall_start_timeout")
                    return "wall_start_failed_waiting_for_stop"
                if k == EventKind.TURN_SKIPPED:
                    self._sweep()  # No motion was issued at the verified stop.
                else:
                    self._cancel("wall_sweep")
                return "wall_start_aligned"
            if k == EventKind.TURN_SKIPPED and self.now < self.operation_deadline:
                if self.turn_mode == "retry":
                    self.candidate = self.sign_record = None
                    self._resume()
                    return "retry_view_unavailable"
                if not self._confirm():  # No motion was sent after the verified stop.
                    return "confirmation_range_unavailable"
                return "already_aligned_or_no_position"
            if k in (EventKind.TURN_DONE, EventKind.TURN_FAILED, EventKind.TURN_SKIPPED):
                self._cancel("confirm")
                return "turn_finished_waiting_for_stop" if k == EventKind.TURN_DONE else "turn_failed_waiting_for_stop"
        if self.state == State.CONFIRM and e.token == self.operation_token:
            if k in (EventKind.CONFIRM_SUCCEEDED, EventKind.CONFIRM_FAILED, EventKind.CONFIRM_TIMEOUT):
                success = k == EventKind.CONFIRM_SUCCEEDED and self.now < self.operation_deadline
                return self._confirmation_done(success, e.data.get("evidence"))
        if self.state == State.RESUME and k == EventKind.GOAL_VALIDATED:
            return self._goal_validated(e)
        return "irrelevant_or_stale_event"

    def _goal_validated(self, e, recovering=False):
        if recovering and not (self.recovery_healthy and self.recovery_cancelled):
            return "recovery_not_ready"
        if e.token is None or e.token != self.validation_token:
            return "stale_validation_result"
        valid = e.data.get("valid")
        if type(valid) is not bool:
            raise ValueError("goal validity must be bool")
        if self.now >= self.validation_deadline:
            valid = False
        goal = self.recovery_source[2] if recovering else self.saved_goal
        self.validation_token = None
        self.saved_goal = None
        if valid and goal is not None:
            self._navigate(goal)
        else:
            self._select()
        return "saved_goal_resumed" if valid and goal is not None else "saved_goal_invalid"

    def _navigation_failed(self, reason, active):
        """Ordinary goal failure: pick another goal; no recovery episode is used.

        `active` means the old navigation may still be driving (a timeout), so
        the cancel barrier must complete before the next goal is requested.
        Repeated failures stay bounded by stagnation and the mission budget.
        """
        failed = self.goal
        self._switched_goal = None
        self.saved_goal = None  # The failed goal is never resumed implicitly.
        if active:
            self.failed_goal = failed
            self._cancel("reselect")
        else:
            self._select(failed)
        return reason

    def _tick(self, e):
        c = self.config
        for token, (candidate, deadline) in tuple(self.pending_registrations.items()):
            if self.now >= deadline:
                # Uncertain registration must not be re-submitted automatically.
                return self._end(False, "registration_ack_timeout")
        if self._stalled():
            return self._end(False, "persistent_stagnation")
        if self.state == State.HALT_RECOVER:
            if self.now >= self.recovery_deadline:
                return self._end(False, "recovery_timeout")
            if self.cancel_token is not None and self.now >= self.cancel_deadline:
                return self._end(False, "unrecoverable_cancel_failure")
            if self.validation_token is not None and self.now >= self.validation_deadline:
                self.validation_token = None
                self._select()
                return "recovery_goal_validation_timeout"
            return "recovery_waiting"
        if self.cancel_token is not None:
            if self.now >= self.cancel_deadline:
                return self._halt("cancel_ack_timeout")
            return "waiting_for_cancel"
        if self.state == State.LOCALIZATION_HOLD:
            if self.localization_unstable:
                return "waiting_for_localization"
            self._resume()
            return "localization_stop_resumed"
        if self.state == State.RESUME:
            if self.saved_goal is None or self.now >= self.validation_deadline:
                self.saved_goal = None
                self.validation_token = None
                self._select()
                return "resume_without_valid_goal"
            return "waiting_for_goal_validity"
        if self.state == State.CONFIRM:
            if self.now >= self.operation_deadline:
                return self._confirmation_done(False)
            return "confirming"
        if self.state == State.TURNING:
            if self.now >= self.operation_deadline:
                if self.turn_mode == "wall_start":
                    self._stop_failed_wall("wall_start_timeout")
                    return "wall_start_timeout_waiting_for_stop"
                self._cancel("confirm")
                return "turn_timeout_waiting_for_stop"
            return "turning"
        if self.state == State.VIEWPOINT_SWEEP:
            if self.now >= self.operation_deadline:
                # The rotation may still be running: stop it behind the cancel
                # barrier, then select another goal. Only an unacknowledged
                # cancel enters recovery (as for a navigation timeout).
                self.failed_goal = None
                if self._wall_goal():
                    self._stop_failed_wall("sweep_timeout")
                else:
                    self._cancel("reselect")
                return "sweep_timeout_reselect"
            return "sweeping"
        if self.state == State.EXPLORE and self.phase == Phase.SELECTING:
            if self.recheck_at is not None and self.now >= self.recheck_at:
                self._select()
                return "frontier_recheck_requested"
            if self.selection_token is not None and self.now >= self.selection_deadline:
                return self._halt("selection_timeout")
        if self.state == State.EXPLORE and self.phase == Phase.NAVIGATING:
            wall_length = e.data.get("current_wall_length_m")
            if (self._wall_goal() and e.data.get("wall_gain_goal_id") == self.goal.goal_id
                    and e.data.get("wall_gain_nav_token", self.nav_token) == self.nav_token
                    and type(wall_length) in (int, float) and math.isfinite(wall_length)
                    and wall_length >= 0. and self.goal.data.expected_wall_length_m != wall_length):
                candidate = replace(self.goal.data, expected_wall_length_m=wall_length)
                self.goal = replace(self.goal, data=candidate)
            if self.now - self.goal_started_at >= c.navigation_timeout_s:
                return self._navigation_failed("navigation_timeout", active=True)
            if (self.now - self.goal_started_at >= c.minimum_hold_s
                    and self.now - self.last_reassessment >= c.reassess_interval_s):
                self.last_reassessment = self.now
                try:
                    decision = self.strategy.reassess(ReassessmentContext(
                        self.now, self.goal, self.goal_started_at, dict(e.data, nav_token=self.nav_token),
                        self.goal_from_switch, self.effective_switches))
                except Exception:
                    return self._end(False, "strategy_exception")
                if (not isinstance(decision, Decision) or
                        (decision.replacement is not None and not isinstance(decision.replacement, Goal))):
                    return self._end(False, "invalid_strategy_decision")
                if decision.replacement is not None and decision.replacement.goal_id != self.goal.goal_id:
                    self.replacement = decision.replacement
                    self.saved_goal = self.goal
                    self._cancel("switch")
                    return "strategy_requested_switch"
                return "strategy_hold"
        return "tick_no_change"
