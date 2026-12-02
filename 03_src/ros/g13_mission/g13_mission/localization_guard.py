"""Coordinate map-frame changes with the mission's sign memory and audit trail."""
from dataclasses import fields

from g13_mission_logic.state_machine import EventKind as E
from .slam_jump import JumpDetector, JumpSettings


class LocalizationGuard:
    def __init__(self, param):
        self.enabled = param("slam.guard_enabled", True)
        defaults = JumpSettings()
        self.detector = JumpDetector(JumpSettings(**{
            f.name: param("slam." + f.name, getattr(defaults, f.name)) for f in fields(defaults)}))
        self.details = []
        self.stable_stamp_ns = None

    def reject_trigger(self):
        if self.enabled and self.detector.active is not None:
            self.details[-1]["rejected_triggers"] += 1
            return True
        return False

    def observation_rejection(self, obs, association):
        if not self.enabled:
            return None
        if self.detector.active is not None:
            # A trigger is an incoming candidate of a required class with a usable
            # position (or a trusted ID). Do not claim a slot to count it.
            eligible = (association.inventory.get(obs.target_id) == obs.class_label
                        if association.mode == "trust_id" else
                        obs.class_label in association.counts and obs.usable())
            if eligible:
                self.reject_trigger()
            return "localization_unstable"
        if self.stable_stamp_ns is not None and obs.stamp_ns < self.stable_stamp_ns:
            return "image_before_localization_settled"
        return None

    def discard_queued_signs(self, node):
        retained = []
        for kind, token, data in node.events:
            if kind == E.CONFIRM_SUCCEEDED or kind == E.CONFIRM_FAILED:
                continue
            queued_revisit = kind == E.NAV_ARRIVED and "target_id" in data
            if kind == E.CANDIDATE or queued_revisit:
                self.reject_trigger()
                node.association.holds.pop(data["target_id"], None)
                if not queued_revisit:
                    continue
                # Deliver the navigation acknowledgement without a sign claim.
                data = {k: v for k, v in data.items() if k not in
                        ("target_id", "fallback_id", "position", "robot_pose", "class_label")}
            retained.append((kind, token, data))
        node.events.clear()
        node.events.extend(retained)

    def observe(self, node, now, transform):
        edge = self.detector.update(now, transform)
        if edge is None:
            return
        jump = self.detector.jumps[-1]
        machine = node.machine
        if edge == "started":
            node.register.note_localization_jump()
            candidate = machine.candidate if machine is not None else None
            self.details.append(dict(affected_confirmation=None if candidate is None else {
                "target_id": candidate, "state": machine.state.value, "operation_token": machine.operation_token,
                "cancel_purpose": machine.cancel_purpose, "guard_enabled": self.enabled}, rejected_triggers=0))
            if self.enabled:
                if candidate is not None:
                    node.association.holds.pop(candidate, None)
                node.confirm = node.confirm_token = None
                self.discard_queued_signs(node)
                if machine is not None:
                    node.enqueue(E.LOCALIZATION_JUMP)
        elif self.enabled:
            correction = jump.correction
            node.association.rebase_positions(correction.position)
            if node.revisit_work is not None:
                node.revisit_work["rejected"].clear()  # These candidate coordinates belonged to the old map.
            if machine is not None:
                machine.reframe_sign_memory(correction)
                node.enqueue(E.LOCALIZATION_SETTLED)
            else:
                node.attempts.reframe(correction)
            self.stable_stamp_ns = round(now * 1e9)

        row = dict(at=now, event="localization_jump_" + edge, epoch=len(self.details),
                   guard_enabled=self.enabled, **jump.as_dict(), **self.details[-1],
                   affected_map_memory=["wall_view_anchors", "frontier_cooldowns", "frontier_visits"])
        node.output.log("adapter", row)
        node.get_logger().warning(
            f"map->odom jump {len(self.details)} {edge} at {now:.3f}s: "
            f"{row['translation_m']:.3f} m, {row['yaw_deg']:.2f} deg, "
            f"settle_timeout={jump.timed_out}, guard={self.enabled}")

    def summary(self, records):
        return dict(localization_jump_count=len(self.details), localization_suspect=bool(self.details),
                    localization_jumps=[dict(epoch=n, **jump.as_dict(), **detail)
                        for n, (jump, detail) in enumerate(zip(self.detector.jumps, self.details), 1)],
                    registrations_crossing_jumps=[
                        dict(target_id=r.target_id, localization_epoch=r.localization_epoch,
                             jumps_since_registration=r.jumps_since_registration)
                        for r in records if r.jumps_since_registration])
