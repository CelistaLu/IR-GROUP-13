"""Planar map<-odom discontinuities. Times are ROS simulation seconds, yaw is radians."""
from collections import deque
from dataclasses import asdict, dataclass
import math


def wrap(angle):
    return math.remainder(angle, math.tau)


@dataclass(frozen=True)
class SE2:
    x: float
    y: float
    yaw: float

    def _xy(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c*x - s*y, self.y + s*x + c*y

    def position(self, xyz):
        return (*self._xy(xyz[0], xyz[1]), xyz[2])

    def pose(self, pose):
        return (*self._xy(pose[0], pose[1]), wrap(self.yaw + pose[2]))

    def compose(self, other):
        return SE2(*self._xy(other.x, other.y), wrap(self.yaw + other.yaw))

    def inverse(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return SE2(-c*self.x - s*self.y, s*self.x - c*self.y, -self.yaw)

    def change(self, newer):
        """Translation of the TF origin and signed shortest yaw change, in m and degrees."""
        return math.hypot(newer.x-self.x, newer.y-self.y), math.degrees(wrap(newer.yaw-self.yaw))

    def differs(self, other, translation_m, yaw_deg):
        distance, angle = self.change(other)
        return distance >= translation_m or abs(angle) >= yaw_deg


@dataclass(frozen=True)
class JumpSettings:
    jump_window_s: float = 2.
    jump_translation_m: float = .5
    jump_yaw_deg: float = 5.
    settle_s: float = 3.
    settle_translation_m: float = .05
    settle_yaw_deg: float = 1.
    settle_timeout_s: float = 15.

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in asdict(self).values()):
            raise ValueError("SLAM jump thresholds and durations must be positive and finite")


@dataclass
class Jump:
    before_at: float
    before: SE2
    started_at: float
    trigger: SE2
    after: SE2
    settled_at: float | None = None
    timed_out: bool = False

    @property
    def correction(self):
        return self.after.compose(self.before.inverse())

    def as_dict(self):
        distance, angle = self.before.change(self.after)
        trigger_m, trigger_deg = self.before.change(self.trigger)
        return dict(asdict(self), translation_m=distance, yaw_deg=angle,
                    trigger_translation_m=trigger_m, trigger_yaw_deg=trigger_deg,
                    settle_duration_s=None if self.settled_at is None else self.settled_at-self.started_at)


class JumpDetector:
    """Emit one start and one settlement per episode; missing TF breaks sample continuity."""

    def __init__(self, settings=JumpSettings()):
        self.settings = settings
        self.samples = deque()
        self.active = None
        self.jumps = []

    def update(self, now, transform):
        s = self.settings
        if transform is None or not all(math.isfinite(v) for v in (transform.x, transform.y, transform.yaw)):
            self.samples.clear()
            return None
        if self.samples and (now < self.samples[-1][0] or now-self.samples[-1][0] > s.jump_window_s):
            self.samples.clear()
        if self.samples and now == self.samples[-1][0]:
            return None
        if self.active is None:
            while self.samples and now-self.samples[0][0] > s.jump_window_s + 1e-9:
                self.samples.popleft()
            for at, old in self.samples:
                if old.differs(transform, s.jump_translation_m, s.jump_yaw_deg):
                    self.active = Jump(at, old, now, transform, transform)
                    self.jumps.append(self.active)
                    self.samples.clear()
                    self.samples.append((now, transform))
                    return "started"
            self.samples.append((now, transform))
            return None

        jump = self.active
        jump.after = transform
        # Keep the longest contiguous suffix in which no pair reaches a settling limit.
        while self.samples and any(old.differs(transform, s.settle_translation_m, s.settle_yaw_deg)
                                   for _, old in self.samples):
            self.samples.popleft()
        self.samples.append((now, transform))
        stable = now-self.samples[0][0] >= s.settle_s - 1e-9
        if not stable and now-jump.started_at < s.settle_timeout_s - 1e-9:
            return None
        jump.settled_at, jump.timed_out = now, not stable
        self.active = None
        self.samples.clear()
        self.samples.append((now, transform))
        return "settled"
