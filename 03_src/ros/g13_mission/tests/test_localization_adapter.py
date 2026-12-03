"""Exercise TF edges and the real observation callback without starting a ROS node."""
from collections import deque
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock

from tf2_ros import TransformException
from g13_interfaces.msg import MappedObservation
from g13_mission.localization_guard import LocalizationGuard
from g13_mission.node import MissionNode
from g13_mission.slam_jump import SE2
from g13_mission.support import Association, ConfirmationEvidence
from g13_mission_logic.state_machine import Event, EventKind as E, MissionMachine, State
from g13_mission_logic.strategies import BaselineStrategy, ProposedStrategy
from g13_target_register import Confirmation, TargetRegister


def make_node(policy, enabled=True):
    association = Association({"first": "EXIT", "second": "EXIT", "third": "VALVE"}, "class_position")
    machine = MissionMachine(association.required, strategy=policy)
    guard = LocalizationGuard(lambda key, default: enabled if key == "slam.guard_enabled" else default)
    node = SimpleNamespace(localization=guard, register=TargetRegister(association.required, min_valid_detections=1),
                           association=association, attempts=machine.attempts, machine=machine, output=Mock(),
                           events=deque(), robot_pose=(0., 0., 0.), confirm=None, confirm_token=None, revisit_work=None,
                           get_logger=Mock(), now=lambda: node.clock, clock=0., grid=None, max_incidence=60.,
                           camera_x=.064, camera_y=-.047)
    node.enqueue = lambda kind, token=None, **data: node.events.append((kind, token, data))
    node.confirmed_nearby = MethodType(MissionNode.confirmed_nearby, node)
    node.view_incidence = MethodType(MissionNode.view_incidence, node)
    machine.dispatch(Event(E.SYSTEM_READY, 0.))
    return node


def see(node, stamp, x=1.):
    msg = MappedObservation()
    ns = round(stamp * 1e9)
    msg.observation_header.stamp.sec, msg.observation_header.stamp.nanosec = divmod(ns, 10**9)
    msg.observation_header.frame_id = "inspection_camera_optical_frame"
    msg.header.stamp, msg.header.frame_id = msg.observation_header.stamp, "map"
    msg.valid, msg.target_id, msg.class_label, msg.image_ref = True, "", "EXIT", str(ns) + ".png"
    msg.map_pose.position.x, msg.map_pose.position.z = x, .3
    MissionNode.on_observation(node, msg)


def dispatch(node, at):
    batch = [Event(kind, at, token, data) for kind, token, data in node.events]
    node.events.clear()
    return node.machine.dispatch_many(batch)


class LocalizationAdapterTests(unittest.TestCase):
    def test_abort_releases_slot_invalidates_queued_success_and_rejects_pre_settle_images(self):
        for policy in (BaselineStrategy(), ProposedStrategy()):
            with self.subTest(strategy=type(policy).__name__):
                node = make_node(policy)
                guard, machine = node.localization, node.machine
                guard.observe(node, 0., SE2(0., 0., 0.))
                node.clock = .1
                see(node, .1)
                dispatch(node, .1)
                machine.dispatch(Event(E.CANCEL_ACK, .2, machine.cancel_token))
                machine.dispatch(Event(E.TURN_SKIPPED, .3, machine.operation_token))
                self.assertEqual(machine.state, State.CONFIRM)
                key = machine.candidate
                node.confirm = ConfirmationEvidence(key, "EXIT", .3, 15., minimum=1)
                node.confirm_token = machine.operation_token
                node.clock = 1.
                see(node, .95)
                self.assertEqual(node.events[0][0], E.CONFIRM_SUCCEEDED)
                guard.observe(node, 1., SE2(1., 0., 0.))
                self.assertNotIn(key, node.association.holds)
                self.assertIsNone(node.confirm)
                see(node, 1.)
                dispatch(node, 1.)
                self.assertFalse(machine.attempts.entries)
                self.assertFalse(machine.pending_registrations)
                machine.dispatch(Event(E.CANCEL_ACK, 1.1, machine.cancel_token))
                for at in (2., 3., 4.):
                    guard.observe(node, at, SE2(1., 0., 0.))
                node.enqueue(E.TICK)
                dispatch(node, 4.)
                self.assertEqual(machine.state, State.VIEWPOINT_SWEEP)
                node.clock = 4.1
                see(node, 3.99)
                self.assertFalse(node.events)
                self.assertFalse(node.association.holds)
                see(node, 4.)
                self.assertEqual(node.events[0][0], E.CANDIDATE)
                detail, = guard.summary([])["localization_jumps"]
                self.assertEqual(detail["affected_confirmation"]["target_id"], key)
                self.assertEqual(detail["rejected_triggers"], 1)
                self.assertEqual(node.get_logger.return_value.warning.call_count, 2)

    def test_monitor_only_keeps_evidence_holds_and_motion_and_still_marks_records(self):
        for policy in (BaselineStrategy(), ProposedStrategy()):
            with self.subTest(strategy=type(policy).__name__):
                node = make_node(policy, False)
                guard = node.localization
                key = "C_VALVE_1"
                node.register.register(Confirmation(key, 1, True, "map", 2., 1., 0., "VALVE", .3, "v.png"))
                node.association.mark_registered(key, (2., 1., .3))
                guard.observe(node, 0., SE2(0., 0., 0.))
                guard.observe(node, 1., SE2(1., 0., 0.))
                self.assertFalse(node.events)
                node.clock = 1.1
                see(node, 1.1)
                dispatch(node, 1.1)
                machine = node.machine
                machine.dispatch(Event(E.CANCEL_ACK, 1.2, machine.cancel_token))
                machine.dispatch(Event(E.TURN_SKIPPED, 1.3, machine.operation_token))
                confirmation = ConfirmationEvidence(machine.candidate, "EXIT", 1.3, 12., minimum=2)
                node.confirm, node.confirm_token = confirmation, machine.operation_token
                node.clock = 2.
                see(node, 2.)
                for at in (2., 3., 4.):
                    guard.observe(node, at, SE2(1., 0., 0.))
                self.assertIs(node.confirm, confirmation)
                node.clock = 4.1
                see(node, 3.99)
                self.assertEqual(node.events[0][0], E.CONFIRM_SUCCEEDED)
                self.assertEqual(node.association.instances[key][1], (2., 1., .3))
                report = guard.summary(node.register.records)
                self.assertTrue(report["localization_suspect"])
                self.assertEqual(report["registrations_crossing_jumps"], [
                    dict(target_id=key, localization_epoch=0, jumps_since_registration=1)])

    def test_queued_revisit_keeps_navigation_receipt_without_claim_across_jump(self):
        node = make_node(BaselineStrategy())
        key = "C_EXIT_1"
        node.association.holds[key] = ("EXIT", (1., 0., .3), 3.)
        node.enqueue(E.NAV_ARRIVED, 7, target_id=key, class_label="EXIT", position=(1., 0., .3))
        node.localization.observe(node, 0., SE2(0., 0., 0.))
        node.localization.observe(node, 1., SE2(1., 0., 0.))
        kind, token, data = node.events[0]
        self.assertEqual((kind, token), (E.NAV_ARRIVED, 7))
        self.assertNotIn("target_id", data)
        self.assertFalse(node.association.holds)
        self.assertEqual(node.localization.details[0]["rejected_triggers"], 1)

    def test_pending_revisit_worker_uses_snapshot_and_discards_result_after_reframe(self):
        node = make_node(BaselineStrategy())
        entry = node.attempts.start("EXIT", (1., 0., .3), (0., 0., 0.), 0.)
        node.attempts.fail(entry, (0., 0., 0.), 0.)
        node.revisit_work = {"entry": entry, "rejected": {(2., 1.)}}
        node.tick_hz, node.camera_x, node.camera_y = 5., 0., 0.
        node.revisit_shift, node.revisit_arrival_tolerance, node.revisit_min_range = .2, .25, 1.
        node.robot_xy, node.grid = (0., 0.), (None, .05, (0., 0., 0.))
        node.selector = SimpleNamespace(settings=SimpleNamespace(clearance=.23))
        node.selection_alive = lambda request: True
        node.selection_done, node.next_candidate, node.submit = Mock(), Mock(), Mock()
        request = {"deadline": 10.}
        MissionNode.supplement(node, request)
        _, args, done = node.submit.call_args.args
        snapshot = args[-1]
        node.localization.observe(node, 0., SE2(0., 0., 0.))
        for at in (1., 2., 3., 4.):
            node.localization.observe(node, at, SE2(1., 0., 0.))
        self.assertEqual(snapshot.position, (1., 0., .3))
        self.assertEqual(entry.position, (2., 0., .3))
        self.assertFalse(node.revisit_work["rejected"])
        done([])
        node.selection_done.assert_called_once_with(request, more=True)
        node.next_candidate.assert_not_called()

    def test_no_tf_or_repeated_cached_tf_cannot_start_or_settle_jump(self):
        node = make_node(BaselineStrategy())
        node.tf, node.map_odom_stamp = Mock(), None
        node.health = SimpleNamespace(limits={"tf": 2.})
        def sample(at, x):
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=at, nanosec=0)),
                transform=SimpleNamespace(translation=SimpleNamespace(x=x, y=0.),
                                          rotation=SimpleNamespace(w=1., x=0., y=0., z=0.)))
        node.tf.lookup_transform.side_effect = TransformException("unavailable")
        MissionNode.observe_map_odom(node, 0.)
        self.assertFalse(node.localization.detector.jumps)
        node.tf.lookup_transform.side_effect = None
        node.tf.lookup_transform.return_value = sample(1, 0.)
        MissionNode.observe_map_odom(node, 1.)
        node.tf.lookup_transform.return_value = sample(2, 1.)
        for at in range(2, 20):
            MissionNode.observe_map_odom(node, float(at))
        self.assertIsNotNone(node.localization.detector.active)
        self.assertEqual(len(node.localization.detector.jumps), 1)
        node.tf.lookup_transform.return_value = sample(20, 1.1)
        MissionNode.observe_map_odom(node, 20.)
        self.assertTrue(node.localization.detector.jumps[0].timed_out)
