"""Mock action lifecycle tests; these are NOT live navigation results.

Imports the installed ROS message types, but creates no ROS nodes or servers.
The safety/evidence tests in test_support.py do not require ROS at all.
"""
from concurrent.futures import Future
from collections import deque
from types import SimpleNamespace
import math
import unittest
try:
    from g13_mission.node import MissionNode
    from g13_mission.localization_guard import LocalizationGuard
    from g13_mission.support import StopDetector
    from g13_mission_logic.state_machine import ActionKind, EventKind, Phase
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


class FakeHandle:
    accepted = True
    def __init__(self):
        self.calls = 0
    def cancel_goal_async(self):
        self.calls += 1
        future = Future()
        future.set_result(SimpleNamespace(return_code=0))
        return future


@unittest.skipUnless(ROS_AVAILABLE, 'requires installed ROS types, no live ROS graph')
class ActionAdapterTests(unittest.TestCase):
    def test_installed_cleanup_import_path(self):
        import numpy as np
        from g13_frontiers.frontier_core import Candidate
        from g13_frontiers.frontier_cleanup import on_route_cleanup
        destination = Candidate(1., 1., 0., 4, 1., 1.)
        self.assertEqual(on_route_cleanup([], destination, np.zeros((30, 30)), .1, (0., 0., 0.)), [])

    def harness(self):
        h = SimpleNamespace()
        h.localization = LocalizationGuard(lambda name, default: default)
        h.logs, h.events = [], []
        h.output = SimpleNamespace(log=lambda name, row: h.logs.append((name, row)))
        h.now = lambda: 2.
        h.enqueue = lambda *args, **kwargs: h.events.append((args, kwargs))
        h.operations = []
        h.stop = StopDetector()
        for i in range(11):
            h.stop.observe(1.+i*.1, 1.+i*.1, 0., 0.)
        h.cancel_request = (33, 5.)
        h.stop_pending = True
        h.pending_save = None
        h.all_terminal = lambda: all(op['terminal'] for op in h.operations)
        h.launch_motion = lambda op: None
        return h

    def test_late_acceptance_is_cancelled_once(self):
        h = self.harness()
        op = {'kind': 'nav', 'token': 7, 'sent': True, 'terminal': False,
              'cancel_requested': False, 'cancel_sent': False, 'handle': None}
        MissionNode.cancel_motion(h, op)
        self.assertTrue(op['cancel_requested'])
        handle = op['handle'] = FakeHandle()
        MissionNode.cancel_motion(h, op)
        MissionNode.cancel_motion(h, op)
        self.assertEqual(handle.calls, 1)

    def test_cancel_response_does_not_prove_terminal(self):
        h = self.harness()
        h.operations = [{'sent': True, 'terminal': False}]
        MissionNode.update_cancel(h, 2.)
        self.assertFalse(h.events)

    def test_terminal_and_measured_dwell_required(self):
        h = self.harness()
        h.operations = [{'sent': True, 'terminal': True}]
        MissionNode.update_cancel(h, 2.)
        self.assertEqual(h.events[0][0], (EventKind.CANCEL_ACK, 33))

    def test_missing_odometry_cannot_ack(self):
        h = self.harness()
        h.stop = StopDetector()
        MissionNode.update_cancel(h, 2.)
        self.assertFalse(h.events)
        MissionNode.update_cancel(h, 5.)
        self.assertEqual(h.events[0][0], (EventKind.CANCEL_FAILED, 33))

    def test_deadline_is_exclusive_even_if_now_stopped(self):
        h = self.harness()
        h.cancel_request = (33, 2.)
        MissionNode.update_cancel(h, 2.)
        self.assertEqual(h.events[0][0], (EventKind.CANCEL_FAILED, 33))

    def test_unsent_goal_is_safely_cancelled(self):
        h = self.harness()
        op = {'kind': 'spin', 'token': 8, 'sent': False, 'terminal': False,
              'cancel_requested': False, 'cancel_sent': False, 'handle': None}
        MissionNode.cancel_motion(h, op)
        self.assertTrue(op['terminal'])

    def test_standalone_stop_without_odom_fails_at_deadline(self):
        h = self.harness()
        h.stop = StopDetector()
        h.cancel_request = None
        h.config = SimpleNamespace(cancel_timeout_s=5.)
        MissionNode.update_cancel(h, 4.9)
        self.assertFalse(h.events)
        MissionNode.update_cancel(h, 5.)
        self.assertEqual(h.events[0][0], (EventKind.FATAL,))

    def spin(self, h, cancel_requested=False):
        h.sweep_failures = 0
        return {'kind': 'spin', 'token': 9, 'goal': None, 'terminal': False,
                'cancel_requested': cancel_requested}

    def test_refused_spin_reports_sweep_failure_immediately(self):
        h = self.harness()
        op = self.spin(h)
        MissionNode.motion_finished(h, op, 6, 703)  # Spin COLLISION_AHEAD
        self.assertEqual(h.events, [((EventKind.SWEEP_FAILED, 9), {'status': 6, 'error': 703})])
        self.assertEqual(h.sweep_failures, 1)
        self.assertTrue(op['terminal'])

    def test_rejected_spin_goal_reports_sweep_failure(self):
        h = self.harness()
        MissionNode.motion_finished(h, self.spin(h), 6, 'goal_rejected')
        self.assertEqual(h.events[0][0], (EventKind.SWEEP_FAILED, 9))

    def test_cancelled_spin_reports_nothing(self):
        h = self.harness()
        MissionNode.motion_finished(h, self.spin(h, cancel_requested=True), 5, 0)
        self.assertFalse(h.events)
        self.assertEqual(h.sweep_failures, 0)

    def test_completed_spin_reports_done(self):
        h = self.harness()
        MissionNode.motion_finished(h, self.spin(h), 4, 0)
        self.assertEqual(h.events, [((EventKind.SWEEP_DONE, 9), {})])
        self.assertEqual(h.sweep_failures, 0)

    def test_startup_spin_without_goal_requests_a_full_relative_revolution(self):
        h = self.harness()
        h.sweep_angle, h.tick_hz = 2*math.pi, 5.
        sent = []
        h.send_motion = lambda *args: sent.append(args)
        MissionNode.execute(h, SimpleNamespace(kind=ActionKind.START_SWEEP, token=18,
                                               data={"goal": None, "deadline": 22.}))
        self.assertEqual(sent[0][:2], ("spin", 18))
        self.assertAlmostEqual(sent[0][2].target_yaw, 2*math.pi, places=5)
        self.assertIsNone(sent[0][3])

    def test_turn_uses_relative_yaw_across_pi_and_reports_separate_receipt(self):
        h = self.harness()
        h.robot_pose = (0., 0., math.radians(179))
        h.camera_x = h.camera_y = 0.
        h.turn_threshold = math.radians(1)
        h.turn_overshoot = 0.  # Pure geometry here; compensation is tested separately.
        h.machine, h.tick_hz = SimpleNamespace(goal=None), 5.
        sent = []
        h.send_motion = lambda *args: sent.append(args)
        position = (math.cos(math.radians(-179)), math.sin(math.radians(-179)), .5)
        data = dict(mode="align", position=position, target_id="slot", deadline=12.)
        MissionNode.start_turn(h, 19, data)
        self.assertAlmostEqual(math.degrees(sent[0][2].target_yaw), 2., places=4)
        op = dict(kind="turn", token=19, goal=None, terminal=False, cancel_requested=False)
        MissionNode.motion_finished(h, op, 6, 703)
        self.assertEqual(h.events[0][0], (EventKind.TURN_FAILED, 19))
        self.assertTrue(op["terminal"])

    def test_sign_turn_and_arc_reset_are_shortened_by_measured_overshoot(self):
        from g13_mission_logic.strategies import Goal
        h = self.harness()
        h.robot_pose = (0., 0., 0.)
        h.camera_x = h.camera_y = 0.
        h.turn_threshold, h.turn_overshoot = math.radians(8.), math.radians(5.)
        h.wall_start_tolerance = math.radians(4.)
        h.machine, h.tick_hz = SimpleNamespace(goal=None), 5.
        sent = []
        h.send_motion = lambda *args: sent.append(args)
        bearing = math.radians(20.)
        MissionNode.start_turn(h, 21, dict(mode="align", target_id="slot", deadline=12.,
                                           position=(2*math.cos(bearing), 2*math.sin(bearing), .5)))
        self.assertAlmostEqual(math.degrees(sent[-1][2].target_yaw), 15., places=4)
        turn = next(row for name, row in h.logs if row.get("event") == "sign_turn")
        self.assertAlmostEqual(math.degrees(turn["relative_yaw"]), 20., places=4)
        self.assertAlmostEqual(math.degrees(turn["commanded_yaw"]), 15., places=4)
        for start_deg, command in ((-15., -10.), (3., None)):
            goal = Goal("wall", SimpleNamespace(kind="wall_view", yaw=math.radians(start_deg)))
            count = len(sent)
            MissionNode.restore_wall_start(h, 22, {"goal": goal, "deadline": 10.})
            if command is None:  # Within the arc-start tolerance: no motion.
                self.assertEqual(len(sent), count)
                self.assertEqual(h.events[-1][0], (EventKind.TURN_SKIPPED, 22))
            else:
                self.assertEqual(sent[-1][0], "arc_reset")
                self.assertAlmostEqual(math.degrees(sent[-1][2].target_yaw), command, places=4)

    def test_pending_revisit_requests_another_selection_if_planner_time_is_short(self):
        h = self.harness()
        h.attempts = SimpleNamespace(pending_revisit=lambda: True)
        h.revisit_work, h.tick_hz = None, 5.
        result = []
        h.selection_done = lambda request, more=False: result.append(more)
        MissionNode.supplement(h, {"deadline": 2.2})
        self.assertEqual(result, [True])

    def revisit_arrival(self, h, slot, robot_pose, reason="", incidence=None):
        entry = SimpleNamespace(class_label="VALVE", position=(1., 2., .5), fallback_id=None,
                                failed_pose=(0., 0., 0.))
        h.revisit_goals = {"revisit_2": entry}
        h.revisit_shift = .2
        h.revisit_displacement = lambda candidate, item: MissionNode.revisit_displacement(h, candidate, item)
        h.attempts = SimpleNamespace(match=lambda *args: entry, can_attempt=lambda e, pose: True)
        h.view_incidence, h.max_incidence = lambda position: incidence, 60.
        def claim(*args):
            h.association.last_reason = reason
            return slot
        h.association = SimpleNamespace(mode="class_position", last_reason="stale", claim_revisit=claim)
        h.robot_pose, h.machine = robot_pose, None
        op = dict(kind="nav", token=20, terminal=False, cancel_requested=False,
                  goal=SimpleNamespace(goal_id="revisit_2", data=SimpleNamespace(kind="revisit", x=-.45, y=0.)))
        MissionNode.motion_finished(h, op, 4, 0)
        return entry, next(row for name, row in h.logs if row.get("event") == "revisit_arrival")

    def test_revisit_nav_claims_new_slot_without_changing_frontier_history(self):
        h = self.harness()
        entry, log = self.revisit_arrival(h, "C_VALVE_2", (-.3, 0., 0.))
        self.assertEqual(h.events[0][0], (EventKind.NAV_ARRIVED, 20))
        self.assertEqual(h.events[0][1]["target_id"], "C_VALVE_2")
        self.assertEqual(h.events[0][1]["position"], entry.position)
        self.assertAlmostEqual(log["planned_displacement_m"], .45)
        self.assertAlmostEqual(log["arrival_displacement_m"], .3)
        self.assertFalse(log["displacement_short"] or log["original_pose_fallback"])

    def test_revisit_without_live_slot_sends_no_target_and_logs_short_move(self):
        h = self.harness()
        _, log = self.revisit_arrival(h, None, (-.0075, -.0021, 0.), reason="class_quota_reached")
        self.assertEqual(h.events[0][0], (EventKind.NAV_ARRIVED, 20))
        self.assertNotIn("target_id", h.events[0][1])  # Core: revisit_slot_unavailable.
        self.assertEqual(log["reason"], "class_quota_reached")  # Not the stale reason.
        self.assertTrue(log["displacement_short"])  # The 11-29 branch arrival: 7.8 mm.

    def test_revisit_arrival_applies_incidence_gate_before_claiming_slot(self):
        h = self.harness()
        _, log = self.revisit_arrival(h, "C_VALVE_1", (-.3, 0., 0.), incidence=65.)
        self.assertNotIn("target_id", h.events[0][1])
        self.assertEqual(log["reason"], "sign_too_oblique")

    def test_revisit_rejected_displaced_pose_plans_original_pose_next(self):
        from g13_frontiers.frontier_core import Candidate
        h = self.harness()
        entry = SimpleNamespace(key=12)
        points = [Candidate(x, 1., 0., 0, 1., 0., kind="revisit") for x in (1.2, 1.)]
        r = dict(token=5, candidates=points, index=0, deadline=12., revisit=entry, revisit_frame=None)
        h.selection, h.plan_timeout = r, 2.
        h.selection_alive = lambda req: req is h.selection
        h.revisit_goals = {}
        h.revisit_work = {"entry": entry, "rejected": set()}
        planned = []
        def plan(candidate, deadline, callback):
            planned.append(candidate.x)
            ok = candidate is points[-1]
            callback(ok, 1. if ok else None, None if ok else "path_failed")
        h.plan = plan
        h.next_candidate = lambda req: MissionNode.next_candidate(h, req)
        h.next_candidate(r)
        self.assertEqual(planned, [1.2, 1.])
        self.assertEqual(h.events[0][0], (EventKind.GOAL_SELECTED, 5))
        self.assertEqual(h.events[0][1]["goal"].data.x, 1.)

    def test_wall_validation_uses_remaining_length_and_nav2_planner(self):
        h = self.harness()
        h.grid, h.tick_hz = ("map",), 5.
        h.machine = SimpleNamespace(validation_token=5, validation_deadline=8.)
        goal = SimpleNamespace(data=SimpleNamespace(kind="wall_view"))
        h.submit = lambda f, args, cb: cb(f(*args))
        h.plan = lambda candidate, deadline, cb: cb(True, 1., None)
        h.wall_settings = SimpleNamespace(min_gain_m=.4)
        for length, valid in ((.65, True), (.4, True), (.05, False), (0., False)):
            h.walls = SimpleNamespace(remaining_gain=lambda candidate: length)
            MissionNode.start_validation(h, 5, goal)
            self.assertEqual(h.events[-1], ((EventKind.GOAL_VALIDATED, 5), {"valid": valid}))

    def test_wall_gain_updates_in_metres_and_keeps_laser_gain_empty(self):
        h = self.harness()
        h.grid, h.map_seq, h.wall_image_stamp, h.gain_key = ("map",), 10, 3., None
        data = SimpleNamespace(kind="wall_view", expected_wall_length_m=.4)
        h.machine = SimpleNamespace(goal=SimpleNamespace(goal_id="w", data=data), nav_token=8,
                                    phase=Phase.NAVIGATING)
        h.submit = lambda f, args, cb: cb(f(*args))
        h.walls = SimpleNamespace(remaining_gain=lambda candidate: .25)
        MissionNode.update_gain(h)
        self.assertEqual(h.wall_gain, .25)
        self.assertIsNone(h.current_gain)

    def test_rejected_wall_batches_continue_until_last_viable_candidate(self):
        h = self.harness()
        candidates = [SimpleNamespace(kind="wall_view", x=i) for i in range(11)]
        claimed = []
        h.walls = SimpleNamespace(candidates=lambda *args: [c for c in candidates if c.x not in claimed],
                                  claim=lambda c: (claimed.append(c.x) or True))
        h.candidate_limit, h.tick_hz, h.plan_timeout = 3, 5., 2.
        h.revisit_work = None
        h.robot_xy, h.selector = (0., 0.), SimpleNamespace(settings=SimpleNamespace(clearance=.23))
        h.attempts = SimpleNamespace(pending_revisit=lambda: None)
        h.wall_reject = lambda *args: None
        h.submit = lambda f, args, cb: cb(f(*args))
        h.plan = lambda c, deadline, cb: cb(c.x == 10, 1., "path_failed")
        h.selection_alive = lambda req: req is h.selection
        h.next_candidate = lambda req: MissionNode.next_candidate(h, req)
        h.selection_done = lambda req, more=False: MissionNode.selection_done(h, req, more)
        for token in range(4):
            r = h.selection = dict(token=token, deadline=12.)
            MissionNode.select_wall(h, r)
            expected = EventKind.GOAL_SELECTED if token == 3 else EventKind.SELECT_MORE
            self.assertEqual(h.events[-1][0], (expected, token))
        self.assertEqual(claimed, list(range(11)))
        self.assertEqual(h.events[-1][1]["goal"].data.x, 10)
        r = h.selection = dict(token=4, deadline=12.)
        MissionNode.select_wall(h, r)
        self.assertEqual(h.events[-1][0], (EventKind.NO_GOAL, 4))

    def test_wall_disabled_skips_wall_goals_after_revisits(self):
        h = self.harness()
        h.walls, h.revisit_work = None, None
        h.attempts = SimpleNamespace(pending_revisit=lambda: None)
        h.selection_done = lambda req, more=False: h.events.append(("finished", more))
        h.select_wall = lambda req: MissionNode.select_wall(h, req)
        MissionNode.supplement(h, {})
        self.assertEqual(h.events, [("finished", False)])

    def test_new_revisit_preempts_ranked_wall_candidates(self):
        h = self.harness()
        h.robot_xy, h.revisit_work, h.candidate_limit = (0., 0.), None, 3
        h.attempts = SimpleNamespace(pending_revisit=lambda: object())
        h.selector = SimpleNamespace(settings=SimpleNamespace(clearance=.23))
        h.walls = SimpleNamespace(candidates=lambda *args: [object()])
        h.submit = lambda f, args, cb: cb(f(*args))
        h.selection_alive = lambda req: True
        h.selection_done = lambda req, more=False: h.events.append(("reselect", more))
        MissionNode.select_wall(h, {})
        self.assertEqual(h.events, [("reselect", True)])

    def test_wall_view_cannot_enter_laser_history_or_consume_cleanup_budget(self):
        from g13_frontiers.frontier_core import Candidate
        from g13_frontiers.frontier_selector import FrontierSelector
        selector = FrontierSelector()
        c = Candidate(1., 1., 0., 0, 2., 1., kind="wall_view")
        selector.defer(c, 0.)
        self.assertIsNone(selector.begin(c, None, .1, None))
        self.assertIsNone(selector.finish(c, None, None, .1, None, 0., True))
        self.assertEqual(selector.visits + selector.cooldowns + selector.cleanup_attempts, [])
        self.assertEqual(selector.cleanup_wall_travel_m, 0.)
        self.assertEqual(selector.cleanup_no_gain, 0)

    def test_wall_pose_uses_one_exposure_once_and_keeps_it_until_tf_arrives(self):
        from tf2_ros import TransformException
        h = self.harness()
        h.grid, h.robot_pose, h.wall_map_seq, h.map_seq = ("grid",), (1., 0., 0.), 1, 1
        h.wall_images = deque([(1., 1.), (1.8, 1.8)])
        h.health = SimpleNamespace(limits={"camera": .5})
        h.machine = SimpleNamespace(start_time=0.)
        seen = []
        h.walls = SimpleNamespace(observe=lambda pose, fresh: seen.append(pose))
        h.submit = lambda f, args, cb: cb(f(*args))
        tf = SimpleNamespace(transform=SimpleNamespace(translation=SimpleNamespace(x=1., y=0.),
                        rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
        def too_early(*args):
            raise TransformException("image stamp is ahead of current TF")
        h.tf = SimpleNamespace(lookup_transform=too_early)
        MissionNode.update_wall_coverage(h, 2.)
        self.assertEqual(list(h.wall_images), [(1.8, 1.8)])
        h.tf.lookup_transform = lambda *args: tf
        MissionNode.update_wall_coverage(h, 2.2)
        MissionNode.update_wall_coverage(h, 2.25)
        self.assertEqual(seen, [(1., 0., 0.)])

    def test_wall_arc_uses_own_angle_and_reset_uses_relative_start_heading(self):
        from g13_mission_logic.strategies import Goal
        h = self.harness()
        h.sweep_angle, h.tick_hz = 2*math.pi, 5.
        h.robot_pose = (0., 0., math.radians(-170.))
        h.wall_start_tolerance = math.radians(2.)
        h.turn_overshoot = 0.  # Pure geometry here; compensation is tested separately.
        goal = Goal("wall1", SimpleNamespace(kind="wall_view", arc_rad=math.radians(40.), yaw=math.radians(175.)))
        sent = []
        h.send_motion = lambda *args: sent.append(args)
        data = {"goal": goal, "deadline": 10.}
        MissionNode.restore_wall_start(h, 19, data)
        self.assertEqual(sent[-1][0], "arc_reset")
        self.assertAlmostEqual(math.degrees(sent[-1][2].target_yaw), -15., places=4)
        MissionNode.execute(h, SimpleNamespace(kind=ActionKind.START_SWEEP, token=20, data=data))
        self.assertAlmostEqual(math.degrees(sent[-1][2].target_yaw), 40., places=4)

    def test_existing_lifecycle_service_must_be_active(self):
        responses = iter([2, 3])
        def call_async(request):
            future = Future()
            future.set_result(SimpleNamespace(current_state=SimpleNamespace(id=next(responses))))
            return future
        client = SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)
        state = {'client': client, 'active': False, 'future': None}
        h = SimpleNamespace(lifecycle={'navigator': state}, lifecycle_poll_at=-1.)
        MissionNode.poll_lifecycle(h, 1.)
        self.assertFalse(state['active'])
        MissionNode.poll_lifecycle(h, 1.5)
        self.assertFalse(state['active'])
        MissionNode.poll_lifecycle(h, 2.)
        self.assertTrue(state['active'])
