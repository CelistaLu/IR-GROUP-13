"""ROS-independent policy boundary. A policy cannot execute robot actions."""
from dataclasses import dataclass, field
import math
from typing import Any, Hashable, Mapping, Protocol


@dataclass(frozen=True)
class Goal:
    goal_id: Hashable
    data: Any = None  # Opaque online goal information; no truth dependency.

    def __post_init__(self):
        hash(self.goal_id)


@dataclass(frozen=True)
class ReassessmentContext:
    now: float
    goal: Goal
    goal_started_at: float
    data: Mapping[str, Any] = field(default_factory=dict)
    goal_from_switch: bool = False
    effective_switches: int = 0


@dataclass(frozen=True)
class AlternativeResult:
    """Current value and ranked, reachable replacement from one map snapshot."""
    goal_id: Hashable
    nav_token: int
    map_seq: int
    produced_at: float
    current_gain_m2: float | None
    replacement: Goal | None


@dataclass(frozen=True)
class Decision:
    replacement: Goal | None = None

    @classmethod
    def hold(cls):
        return cls()

    @classmethod
    def switch(cls, goal: Goal):
        if not isinstance(goal, Goal):
            raise TypeError("replacement must be a Goal")
        return cls(goal)


class Strategy(Protocol):
    def reassess(self, context: ReassessmentContext) -> Decision: ...


class BaselineStrategy:
    def reassess(self, context: ReassessmentContext) -> Decision:
        return Decision.hold()


def valid_gain(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value >= 0)


@dataclass(frozen=True)
class ProposedStrategy:
    threshold_m2: float = .25
    result_ttl_s: float = 3.
    max_map_lag: int = 3
    max_switches: int = 3
    # Hold when the robot is this close (straight line) to its goal. V is the
    # unknown area within gain_radius (1.5 m) of the goal, so it falls as the
    # robot's own laser reaches that disc. In the 11-29/30 runs V first fell
    # below 0.25 m^2 at a median 0.95 m from the goal (24 of 30 within 2 m),
    # i.e. seconds before arrival and its camera sweep. 0 disables the guard.
    min_goal_distance_m: float = 2.

    def __post_init__(self):
        for name in ("threshold_m2", "result_ttl_s"):
            value = getattr(self, name)
            if not valid_gain(value) or value == 0:
                raise ValueError(f"{name} must be finite and positive")
        if not valid_gain(self.min_goal_distance_m):
            raise ValueError("min_goal_distance_m must be finite and nonnegative")
        for name in ("max_map_lag", "max_switches"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a nonnegative integer")

    def rejection_reason(self, context: ReassessmentContext) -> str | None:
        if getattr(context.goal.data, "kind", None) != "frontier":
            return "not_frontier"
        if context.goal_from_switch:
            return "goal_from_switch"
        if context.effective_switches >= self.max_switches:
            return "switch_limit"
        guard = self.near_goal_reason(context.data.get("robot_pose"), context.goal)
        if guard is not None:
            return guard

        result = context.data.get("alternative")
        if not isinstance(result, AlternativeResult):
            return "no_alternative"
        if result.goal_id != context.goal.goal_id:
            return "goal_changed"
        if type(result.nav_token) is not int or result.nav_token != context.data.get("nav_token"):
            return "nav_token_changed"
        latest = context.data.get("map_seq")
        if (type(result.map_seq) is not int or type(latest) is not int
                or not 0 <= result.map_seq <= latest):
            return "invalid_map_seq"
        if latest - result.map_seq > self.max_map_lag:
            return "map_lag"
        if not valid_gain(result.produced_at) or not 0 <= context.now - result.produced_at <= self.result_ttl_s:
            return "expired"
        if not valid_gain(result.current_gain_m2):
            return "invalid_current_gain"
        if result.current_gain_m2 >= self.threshold_m2:
            return "current_gain_at_or_above_threshold"

        candidate = result.replacement
        if not isinstance(candidate, Goal):
            return "no_alternative"
        if getattr(candidate.data, "kind", None) != "frontier":
            return "alternative_not_frontier"
        if candidate.goal_id == context.goal.goal_id:
            return "same_goal"
        gain = getattr(candidate.data, "expected_gain_m2", None)
        if not valid_gain(gain) or gain < self.threshold_m2:
            return "alternative_below_threshold"
        return None

    def near_goal_reason(self, robot_xy, goal):
        """Distance guard shared by the policy and the node's job gate (no state)."""
        if self.min_goal_distance_m == 0:
            return None
        try:
            rx, ry = float(robot_xy[0]), float(robot_xy[1])
            gx, gy = float(goal.data.x), float(goal.data.y)
        except (TypeError, ValueError, IndexError, AttributeError):
            return "robot_pose_unavailable"
        if not all(math.isfinite(v) for v in (rx, ry, gx, gy)):
            return "robot_pose_unavailable"
        if math.hypot(gx - rx, gy - ry) < self.min_goal_distance_m:
            return "near_goal"
        return None

    def reassess(self, context: ReassessmentContext) -> Decision:
        if self.rejection_reason(context) is not None:
            return Decision.hold()
        return Decision.switch(context.data["alternative"].replacement)
