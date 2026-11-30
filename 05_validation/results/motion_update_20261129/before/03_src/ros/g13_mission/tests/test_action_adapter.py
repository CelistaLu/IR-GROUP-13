"""Mock action lifecycle tests; these are NOT live navigation results.

Imports the installed ROS message types, but creates no ROS nodes or servers.
The safety/evidence tests in test_support.py do not require ROS at all.
"""
from concurrent.futures import Future
from types import SimpleNamespace
import unittest
try:
    from g13_mission.node import MissionNode
    from g13_mission.support import StopDetector
    from g13_mission_logic.state_machine import EventKind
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
