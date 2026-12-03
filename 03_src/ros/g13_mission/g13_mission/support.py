"""ROS-free evidence, association and safety checks. All times are simulation seconds."""
from collections import Counter
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Observation:
    stamp_ns: int
    received_at: float
    target_id: str
    class_label: str
    valid: bool
    position: tuple[float, float, float] | None
    image_ref: str
    frame_id: str = "map"
    camera_frame: str = "inspection_camera_optical_frame"
    invalid_reason: str = ""

    def usable(self):
        return (self.valid and self.frame_id == "map" and
                self.camera_frame == "inspection_camera_optical_frame" and
                self.position is not None and len(self.position) == 3 and
                all(math.isfinite(v) for v in self.position) and bool(self.image_ref))


class Association:
    """trust_id: inventory IDs. class_position: C-generated slots `C_<CLASS>_<n>`.

    class_position reserves a slot at the mean position of a successful far
    confirmation. Only registration makes it a confirmed instance. A raw sighting
    holds a slot while the core still refers to it (waiting for cancel,
    turning, confirming, registration pending) or for `hold_s` after its
    latest sighting. A noisy or spurious sighting therefore never consumes a
    class quota permanently.
    """

    def __init__(self, inventory, mode="trust_id", radius=.5, hold_s=2.):
        if mode not in ("trust_id", "class_position") or not math.isfinite(radius) or radius <= 0:
            raise ValueError("invalid association mode/radius")
        if not math.isfinite(hold_s) or hold_s <= 0:
            raise ValueError("association hold must be positive")
        if not inventory or any(not k or not v for k, v in inventory.items()):
            raise ValueError("empty target inventory")
        self.inventory = dict(inventory)
        self.mode, self.radius, self.hold_s = mode, radius, hold_s
        self.counts = Counter(inventory.values())
        if mode == "trust_id":
            self._required = dict(self.inventory)
        else:
            # Class-count slots, NOT identities from B's scene inventory.
            self._required = {f"C_{label}_{i}": label for label, n in sorted(self.counts.items())
                              for i in range(1, n + 1)}
        self.instances = {}  # slot -> (class, confirmed position); permanent
        self.provisional = {}  # same shape; retained until near or fallback registration
        self.holds = {}      # slot -> (class, latest position, held_until); unconfirmed
        self.registered = set()
        self.last_stamps = {}
        self.last_reason = ""

    @property
    def required(self):
        return dict(self._required)

    def rebase_positions(self, transform_position):
        """Move confirmed and temporary anchors into the new map coordinates."""
        self.instances = {key: (label, transform_position(position))
                          for key, (label, position) in self.instances.items()}
        self.provisional = {key: (label, transform_position(position))
                            for key, (label, position) in self.provisional.items()}
        self.holds = {key: (label, transform_position(position), until)
                      for key, (label, position, until) in self.holds.items()}

    def associate(self, obs, busy=lambda slot: False):
        """Return the key for one observation, or None with `last_reason`.

        `busy(slot)` reports whether the mission core still refers to a slot;
        see `core_slot_busy`. trust_id ignores it.
        """
        self.last_reason = ""
        if obs.class_label not in self.counts:
            self.last_reason = "unrequired_class"
            return None
        if self.mode == "trust_id":
            if self.inventory.get(obs.target_id) != obs.class_label:
                self.last_reason = "unknown_id_class_pair"
                return None
            key = obs.target_id
        else:
            if not obs.usable():
                self.last_reason = "position_required"
                return None
            key = self._slot(obs.class_label, obs.position, obs.received_at, busy)
            if key is None:
                return None
        if obs.stamp_ns <= self.last_stamps.get(key, -1):
            self.last_reason = "duplicate_or_old_image"
            return None
        self.last_stamps[key] = obs.stamp_ns
        return key

    def claim_revisit(self, label, position, original_id, now, busy):
        """Claim a live quota at arrival without fabricating a detection or image stamp."""
        self.last_reason = ""
        if self.mode == "trust_id":
            key = original_id if self.inventory.get(original_id) == label else None
        else:
            key = self._slot(label, position, now, busy)
        if key in self.registered:
            self.last_reason = "already_registered"
            return None
        return key

    def _slot(self, label, position, now, busy):
        anchors = [key for group in (self.instances, self.provisional)
                   for key, (c, p) in group.items()
                   if c == label and math.dist(p, position) <= self.radius]
        if len(anchors) > 1:
            self.last_reason = "ambiguous_cluster"
            return None
        if anchors:
            return anchors[0]
        # Release holds the core no longer needs and that were not seen recently.
        for k in [k for k, (_, _, until) in self.holds.items() if now >= until and not busy(k)]:
            del self.holds[k]
        held = [k for k, (c, p, _) in self.holds.items()
                if c == label and math.dist(p, position) <= self.radius]
        if len(held) > 1:
            self.last_reason = "ambiguous_cluster"
            return None
        if held:
            key = held[0]
        else:
            free = [k for k, c in self._required.items()
                    if c == label and k not in self.instances and k not in self.provisional and k not in self.holds]
            if not free:
                self.last_reason = "class_quota_reached"
                return None
            key = free[0]
        # An unconfirmed anchor follows the latest sighting of that sign.
        self.holds[key] = (label, tuple(position), now + self.hold_s)
        return key

    def mark_provisional(self, key, position):
        """Reserve the confirmed board's quota without reporting it as registered."""
        if self.mode == "class_position":
            self.provisional[key] = (self._required[key], tuple(position))
            self.holds.pop(key, None)

    def mark_registered(self, key, position=None):
        """Record an ACCEPTED registration; class_position anchors it permanently."""
        self.registered.add(key)
        if self.mode == "class_position":
            if position is None or len(position) != 3 or not all(math.isfinite(v) for v in position):
                raise ValueError("class_position registration needs the confirmed position")
            self.instances[key] = (self._required[key], tuple(position))
            self.provisional.pop(key, None)
            self.holds.pop(key, None)


def core_slot_busy(machine, slot, now):
    """Hold a slot throughout braking, turning, confirmation and registration."""
    if machine is None:
        return False
    if machine.candidate == slot:
        return True
    failed = machine.recovery_failed_candidate
    if failed is not None and failed[0] == slot:
        return True
    return any(candidate == slot for candidate, _ in machine.pending_registrations.values())


class ConfirmationEvidence:
    def __init__(self, target_id, class_label, started_at, deadline, minimum=3, spread=.3):
        if minimum < 1 or spread <= 0 or deadline <= started_at:
            raise ValueError("invalid confirmation limits")
        self.target_id, self.class_label = target_id, class_label
        self.started_at, self.deadline = started_at, deadline
        self.minimum, self.spread = minimum, spread
        self.observations = {}

    def add(self, key, obs, now):
        if (key != self.target_id or obs.class_label != self.class_label or
                not obs.usable() or not self.started_at <= now < self.deadline or
                not self.started_at <= obs.stamp_ns / 1e9 <= now or
                obs.stamp_ns in self.observations):
            return False
        self.observations[obs.stamp_ns] = obs
        return True

    def result(self):
        rows = list(self.observations.values())
        if len(rows) < self.minimum:
            return None
        # All evidence in this attempt must agree; no cherry-picked inlier subset.
        diameter = max((math.dist(a.position, b.position) for a in rows for b in rows), default=0.)
        if diameter >= self.spread:
            return None
        return {"target_id": self.target_id, "class_label": self.class_label,
                "position": tuple(sum(o.position[i] for o in rows) / len(rows) for i in range(3)),
                "count": len(rows), "spread_m": diameter,
                "image_refs": tuple(o.image_ref for o in rows),
                "image_stamps_ns": tuple(o.stamp_ns for o in rows), "transform_valid": True}


class HealthMonitor:
    def __init__(self, limits):
        if any(not math.isfinite(v) or v <= 0 for v in limits.values()):
            raise ValueError("health limits must be positive")
        self.limits = dict(limits)
        self.samples = {}
        self.odometry_error = False

    def observe(self, sensor, stamp, received):
        if not all(math.isfinite(v) for v in (stamp, received)) or stamp < 0:
            return
        old = self.samples.get(sensor)
        if old is None or stamp > old[0]:
            self.samples[sensor] = (stamp, received)

    def reasons(self, now):
        errors = []
        for key, limit in self.limits.items():
            sample = self.samples.get(key)
            if sample is None:
                errors.append(key + ":missing")
            elif now - sample[0] > limit or now - sample[1] > limit or sample[0] > now + .05:
                errors.append(key + ":stale_or_future")
        if self.odometry_error:
            errors.append("wheel_odometry:ERROR")
        return errors


class StopDetector:
    def __init__(self, dwell=1., max_age=1., max_gap=.25, linear=.02, angular=.05):
        self.dwell, self.max_age, self.max_gap = dwell, max_age, max_gap
        self.linear, self.angular = linear, angular
        self.reset(0.)

    def reset(self, at):
        self.requested_at = at
        self.since = self.last = self.received = None

    def observe(self, stamp, received, linear, angular):
        if stamp < self.requested_at or (self.last is not None and stamp <= self.last):
            return
        ok = (all(math.isfinite(v) for v in (stamp, received, linear, angular)) and
              0 <= received - stamp <= self.max_age and abs(linear) < self.linear and abs(angular) < self.angular)
        if not ok:
            self.since = None
        elif self.last is None or self.since is None or stamp - self.last > self.max_gap:
            self.since = stamp
        self.last, self.received = stamp, received

    def stopped(self, now):
        return (self.since is not None and self.last is not None and
                0 <= now - self.last <= self.max_age and
                0 <= now - self.received <= self.max_age and self.last - self.since >= self.dwell)
