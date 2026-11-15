"""ROS-independent policy boundary. A policy cannot execute robot actions."""
from dataclasses import dataclass, field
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
