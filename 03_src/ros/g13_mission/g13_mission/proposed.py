"""In-navigation Frontier calculations. All selector access runs on the compute worker."""
from collections import Counter
from dataclasses import dataclass
import math

from g13_frontiers.frontier_selector import visible_unknown_area
from g13_mission_logic.state_machine import EventKind, Phase, State
from g13_mission_logic.strategies import AlternativeResult, Goal, ReassessmentContext, valid_gain


def _alternative(selector, grid, robot_xy, now, old, threshold):
    """One immutable map reference for both values, including the selector's ranking."""
    settings = selector.settings
    xy = (old.data.x, old.data.y)
    gain = visible_unknown_area(*grid, xy, settings.gain_radius)
    if not valid_gain(gain):
        return None, None, "invalid_current_gain"
    if gain >= threshold:
        return gain, None, "current_gain_at_or_above_threshold"
    ranked, _ = selector.select(*grid, robot_xy, now)
    for candidate in ranked:
        # find_frontiers admits only reachable_geometry distances >= 0. Its
        # travel_distance is that four-connected distance in metres. Keep the
        # shared score order after removing opportunistic cleanup and neighbours.
        if (candidate.kind == "frontier"
                and math.dist(xy, (candidate.x, candidate.y)) >= settings.visit_radius
                and valid_gain(candidate.expected_gain_m2) and candidate.expected_gain_m2 >= threshold
                and valid_gain(candidate.travel_distance)):
            return gain, candidate, None
    return gain, None, "no_eligible_frontier"


@dataclass
class _Attempt:
    old: Goal
    token: int
    map_seq: int
    gain: float | None = None
    result: AlternativeResult | None = None
    used_lag: int | None = None


class ProposedReassessment:
    def __init__(self, node, policy, retry_interval_s):
        if not valid_gain(retry_interval_s) or retry_interval_s == 0:
            raise ValueError("proposed.retry_interval_s must be positive and finite")
        self.node = node
        self.policy = policy
        self.retry_interval = retry_interval_s
        self.attempt = None
        self.retry = None
        self.outcomes = Counter()
        self.reasons = Counter()
        self.throttled = Counter()

    @property
    def computing(self):
        return self.attempt is not None and self.attempt.result is None

    def _navigation_change(self, attempt):
        machine = self.node.machine
        if machine.goal is None or machine.goal.goal_id != attempt.old.goal_id:
            return "goal_changed"
        if machine.nav_token != attempt.token:
            return "nav_token_changed"
        if (machine.state != State.EXPLORE or machine.phase != Phase.NAVIGATING
                or machine.cancel_token is not None):
            return "navigation_interrupted"
        return None

    def _log(self, event, now, **extra):
        a = self.attempt
        candidate = a.result.replacement if a.result else None
        self.node.output.log("adapter", dict(event=event, at=now, old_goal=a.old, nav_token=a.token,
            map_seq=a.map_seq, latest_map_seq=self.node.map_seq, map_lag=self.node.map_seq-a.map_seq,
            used_map_lag=a.used_lag, produced_at=a.result.produced_at if a.result else None,
            current_gain_m2=a.gain, new_goal=candidate, reachability="safe_grid_connectivity",
            expected_gain_m2=candidate.data.expected_gain_m2 if candidate else None,
            score=candidate.data.score if candidate else None,
            travel_distance_m=candidate.data.travel_distance if candidate else None, **extra))

    def _finish(self, now, outcome, reason, **extra):
        self._log("proposed_alternative_result", now, outcome=outcome, reason=reason, **extra)
        self.outcomes[outcome] += 1
        self.reasons[reason] += 1
        self.attempt = None

    def tick_data(self, now):
        """Return a completed result only while the policy can use that exact snapshot."""
        a, machine = self.attempt, self.node.machine
        data = {"map_seq": self.node.map_seq}
        if a is None or a.result is None or a.used_lag is not None:
            return data
        reason = self._navigation_change(a)
        if reason is None:
            data["alternative"] = a.result
            context = ReassessmentContext(now, machine.goal, machine.goal_started_at,
                dict(data, nav_token=machine.nav_token, robot_pose=self.node.robot_pose),
                machine.goal_from_switch, machine.effective_switches)
            reason = self.policy.rejection_reason(context)
        if reason is not None:
            self._finish(now, "discarded", reason)
            data.pop("alternative", None)
        return data

    def schedule(self, now):
        """Submit work only after this tick's events and their priority have settled."""
        n = self.node
        machine = n.machine
        if self.attempt is not None and self.attempt.result is not None:
            return
        if (machine.state != State.EXPLORE or machine.phase != Phase.NAVIGATING
                or machine.cancel_token is not None or machine.goal is None
                or machine.goal.data.kind != "frontier" or machine.goal_from_switch
                or machine.effective_switches >= self.policy.max_switches
                or now-machine.goal_started_at < machine.config.minimum_hold_s
                or machine.nav_token is None or n.grid is None or n.robot_xy is None
                # Same guard as the policy: no work the policy would hold anyway.
                or self.policy.near_goal_reason(n.robot_xy, machine.goal) is not None):
            return
        identity = (machine.goal.goal_id, machine.nav_token)
        if (n.gain_key is None or n.gain_key[1:3] != identity or not valid_gain(n.current_gain)
                or n.current_gain >= self.policy.threshold_m2):
            return
        if self.attempt is not None:
            self.throttled["worker_busy"] += 1
            return
        if self.retry is not None and self.retry[0] == identity:
            _, not_before, failed_map = self.retry
            if now < not_before or n.map_seq <= failed_map:
                self.throttled["retry_interval" if now < not_before else "map_not_advanced"] += 1
                return
        self._start(now)

    def _start(self, now):
        n = self.node
        a = self.attempt = _Attempt(n.machine.goal, n.machine.nav_token, n.map_seq)

        def compute(grid, robot_xy):
            try:
                gain, candidate, reason = _alternative(n.selector, grid, robot_xy, now,
                                                       a.old, self.policy.threshold_m2)
                error = None
            except Exception as exc:
                gain, candidate, reason, error = None, None, "worker_error", str(exc)
            # Latest simulation-clock sample at completion. This can date the
            # result slightly early, but a delayed pump cannot make it younger.
            return gain, candidate, reason, error, n.last_now

        def completed(reply):
            if self.attempt is not a:  # Forced close already accounted for this job.
                return
            gain, candidate, reason, error, produced_at = reply
            at = n.now()
            a.gain = gain
            if candidate is not None:
                new = Goal(f"proposed_{a.token}_{a.map_seq}", candidate)
                a.result = AlternativeResult(a.old.goal_id, a.token, a.map_seq, produced_at, gain, new)
            changed = self._navigation_change(a)
            if changed:
                self._finish(at, "discarded", changed)
            elif error is not None:
                self._finish(at, "discarded", reason, error=error)
                n.enqueue(EventKind.FATAL, error=error)
            elif candidate is None:
                self.retry = ((a.old.goal_id, a.token), at+self.retry_interval, n.map_seq)
                self._finish(at, "not_found", reason)
            else:
                self.tick_data(at)  # Discard stale arrivals immediately, even between policy ticks.

        n.submit(compute, (n.grid, n.robot_xy), completed)

    def observe(self, step, now):
        """Settle a result after dispatch, including failed cancellation and terminal events."""
        a = self.attempt
        if a is None or a.result is None:
            return
        for record in step.records:
            if record.reason == "strategy_requested_switch":
                a.used_lag = self.node.map_seq-a.map_seq
                self._log("proposed_switch_requested", now)
            elif record.reason == "strategy_switch_applied":
                self._finish(now, "switched", "switch_applied")
                return
            elif a.used_lag is not None and (record.new_state != State.EXPLORE
                    or record.new_phase != Phase.WAIT_CANCEL):
                self._finish(now, "discarded", record.reason)
                return
        if a.used_lag is None:
            self.tick_data(now)

    def close(self, now):
        if self.attempt is not None:
            self._finish(now, "discarded", "node_shutdown")

    def summary(self):
        return dict(proposed_alternatives_by_outcome=dict(self.outcomes),
                    proposed_alternatives_by_reason=dict(self.reasons),
                    proposed_no_switch=self.outcomes["discarded"] + self.outcomes["not_found"],
                    proposed_throttled=sum(self.throttled.values()),
                    proposed_throttled_by_reason=dict(self.throttled))
