"""Camera aiming and bounded confirmation history in map coordinates (ROS free)."""
from dataclasses import dataclass
import math


def relative_yaw(target_yaw, current_yaw):
    delta = target_yaw - current_yaw
    return math.atan2(math.sin(delta), math.cos(delta))


def compensated_turn(delta, overshoot_rad):
    """Relative Spin command expected to stop near `delta` despite a fixed overshoot.

    11-29 motionfix runs: for every Spin of 10-360 deg the integrated
    /cmd_vel up to the next motion exceeded the target by 3-7 deg (median
    about 5.5), and the TF heading after 10-20 deg alignments was 5-6 deg past
    the sign. The command is shortened by the measured overshoot, but never by
    more than half, and never reversed: turns under 10 deg were not measured.
    """
    if not (math.isfinite(overshoot_rad) and overshoot_rad >= 0.):
        raise ValueError("overshoot must be finite and nonnegative")
    return math.copysign(abs(delta) - min(overshoot_rad, abs(delta) / 2.), delta)


def aim_yaw(pose, target, cam_x=.064, cam_y=-.047):
    """World yaw that centers the target for a camera fixed to the rotating base."""
    if pose is None or target is None:
        return None
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    if not math.isfinite(distance) or distance <= abs(cam_y):
        return None
    # In the aimed base frame the target must have lateral coordinate cam_y
    # and positive depth relative to cam_x. The camera rotates with the base.
    if math.sqrt(distance**2 - cam_y**2) <= cam_x:
        return None
    return relative_yaw(math.atan2(dy, dx) - math.asin(cam_y / distance), 0.)


def retry_yaw(pose, target, offset_rad=math.radians(8.), *, cam_x=.064, cam_y=-.047,
              hfov_rad=math.radians(60.), vfov_rad=math.radians(47.),
              sign_width=.48, sign_height=.32, center_above_camera=.22, fit_margin_rad=0.):
    """Return a retry heading only if the full upright sign fits for any sign yaw.

    The heading lies |offset_rad| from the aimed heading, on the side opposite
    the CURRENT heading error, so the robot always turns by about that much or
    more. (Alignment is skipped within 8 deg; a fixed side could then leave the
    view practically unchanged.) When already aimed, either side may be used.
    The sign must also fit if the turn ends `fit_margin_rad` either side of
    that heading (Spin stop error).
    """
    if not (math.isfinite(fit_margin_rad) and fit_margin_rad >= 0.):
        raise ValueError("fit margin must be finite and nonnegative")
    aligned = aim_yaw(pose, target, cam_x, cam_y)
    if aligned is None:
        return None
    error, step = relative_yaw(pose[2], aligned), abs(offset_rad)
    first = math.copysign(1., offset_rad)
    sides = (first, -first) if abs(error) <= math.radians(.5) else (-math.copysign(1., error),)
    for side in sides:
        yaw = relative_yaw(aligned + side * step, 0.)
        if all(_sign_fits(relative_yaw(yaw + slack, 0.), pose, target, cam_x, cam_y, hfov_rad, vfov_rad,
                          sign_width, sign_height, center_above_camera)
               for slack in (-fit_margin_rad, 0., fit_margin_rad)):
            return yaw
    return None


def _sign_fits(yaw, pose, target, cam_x, cam_y, hfov_rad, vfov_rad,
               sign_width, sign_height, center_above_camera):
    co, si = math.cos(yaw), math.sin(yaw)
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    depth, lateral = co * dx + si * dy - cam_x, -si * dx + co * dy - cam_y
    radius = sign_width / 2.
    if depth <= radius:
        return False
    # Unknown sign yaw: contain the whole horizontal disk swept by its two
    # endpoints, including the nearest possible edge for the vertical check.
    half_angle = math.asin(radius / math.hypot(depth, lateral))
    side = abs(math.atan2(lateral, depth)) + half_angle
    vertical = math.atan2(abs(center_above_camera) + sign_height / 2., depth - radius)
    return side <= hfov_rad / 2. and vertical <= vfov_rad / 2.


@dataclass(eq=False)
class SignAttempt:
    key: int
    class_label: str
    position: tuple | None
    fallback_id: object
    attempts: int = 0
    start_pose: tuple | None = None
    failed_pose: tuple | None = None
    failed_at: float | None = None
    revisited: bool = False


class SignAttempts:
    """One entry per spatially associated sign, independent of transient class slots."""
    def __init__(self, radius=.5, cooldown_s=2., movement_m=.2, max_attempts=4):
        if (not all(math.isfinite(n) for n in (radius, cooldown_s, movement_m))
                or radius <= 0 or cooldown_s < 0 or movement_m <= 0
                or type(max_attempts) is not int or max_attempts < 1):
            raise ValueError("invalid sign retry limits")
        self.radius, self.cooldown_s = radius, cooldown_s
        self.movement_m, self.max_attempts = movement_m, max_attempts
        self.entries = {}
        self._next_key = 1

    def match(self, label, position, fallback_id=None):
        same_class = [entry for entry in self.entries.values() if entry.class_label == label]
        if position is not None:
            nearby = [(math.dist(position, entry.position), entry.key, entry)
                      for entry in same_class if entry.position is not None]
            if nearby:
                distance, _, entry = min(nearby)
                if distance <= self.radius:
                    return entry
        # Only a trusted source ID can link a sighting without a location.
        # The adapter leaves fallback_id unset for temporary class-count slots.
        if fallback_id is not None:
            for entry in same_class:
                if entry.fallback_id == fallback_id and (entry.position is None or position is None):
                    return entry
        return None

    def can_attempt(self, entry):
        return entry is None or (entry.key in self.entries and entry.attempts < self.max_attempts)

    def trigger_reason(self, entry, robot_pose, now):
        if not self.can_attempt(entry):
            return "sign_attempt_limit"
        if entry is None or entry.failed_at is None:
            return None
        if now < entry.failed_at + self.cooldown_s:
            return "sign_cooldown"
        if robot_pose is None or entry.failed_pose is None:
            return "missing_robot_pose"
        if math.dist(robot_pose[:2], entry.failed_pose[:2]) + 1.e-9 < self.movement_m:
            return "insufficient_translation"
        return None

    def start(self, label, position, robot_pose, now, fallback_id=None):
        entry = self.match(label, position, fallback_id)
        if entry is None:
            if position is None and fallback_id is None:
                raise ValueError("position or trusted ID is required")
            entry = SignAttempt(self._next_key, label, None, fallback_id)
            self._next_key += 1
            self.entries[entry.key] = entry
        if not self.can_attempt(entry):
            raise ValueError("sign attempt limit reached")
        if position is not None:
            entry.position = tuple(position)
        entry.attempts += 1
        entry.start_pose = tuple(robot_pose) if robot_pose is not None else None
        return entry

    def undo_start(self, entry, previous):
        """Undo only this confirmation window, retaining any earlier failed attempts."""
        if previous is None:
            self.entries.pop(entry.key)
        else:
            entry.position, entry.start_pose = previous
            entry.attempts -= 1

    def reframe(self, transform):
        """Move the spatial ledger into the new map frame without replacing entries."""
        for entry in self.entries.values():
            if entry.position is not None:
                entry.position = transform.position(entry.position)
            if entry.start_pose is not None:
                entry.start_pose = transform.pose(entry.start_pose)
            if entry.failed_pose is not None:
                entry.failed_pose = transform.pose(entry.failed_pose)

    def fail(self, entry, robot_pose, now):
        entry.failed_at = now
        entry.failed_pose = tuple(robot_pose) if robot_pose is not None else entry.start_pose

    def registered(self, entry):
        if entry is not None:
            self.entries.pop(entry.key, None)

    def pending_revisit(self):
        return next((entry for entry in self.entries.values()
                     if entry.failed_at is not None and entry.position is not None
                     and entry.failed_pose is not None and not entry.revisited
                     and self.can_attempt(entry)), None)

    def next_revisit(self):
        entry = self.pending_revisit()
        if entry is not None:
            entry.revisited = True
        return entry
