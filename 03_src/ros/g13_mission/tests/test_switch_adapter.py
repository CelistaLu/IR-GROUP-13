"""Exercise the dispatch/finish and launcher entry points without starting any processes."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from g13_frontiers.frontier_selector import FrontierSelector
from g13_mission.node import MissionNode
from g13_mission.localization_guard import LocalizationGuard
from g13_mission_logic.state_machine import Event, EventKind as E, MissionMachine
from g13_mission_logic.strategies import AlternativeResult, Goal


class SwitchAdapterTests(unittest.TestCase):
    def make_node(self, strategy):
        grid = np.full((60, 60), -1)
        grid[5:55, 5:35] = 0
        n = SimpleNamespace(done=False, last_now=0., grid=(grid, .1, (0., 0., 0.)), map_seq=1,
            robot_xy=(2., 3.), robot_pose=(2., 3., 0.), selector=FrontierSelector(), operations=[],
            health=Mock(), health_was_stale=False, shutdown_requested=False, confirm=None,
            current_gain=.01, gain_key=None, wall_gain=None, events=[], pending_save=None,
            save_future=None, last_telemetry=-1., distance=0., map_wait=6., finish_pending=[],
            goal_switches=0, output=Mock(), clock=0., submit=Mock())
        n.now = lambda: n.clock
        n.localization = LocalizationGuard(lambda name, default: default)
        n.health.reasons.return_value = []
        for name in ("refresh_tf", "pump_jobs", "update_plans", "update_cancel", "update_wall_coverage",
                     "update_gain", "publish_state", "execute"):
            setattr(n, name, Mock())
        for name in ("enqueue", "update_switch_history", "update_finish"):
            setattr(n, name, MethodType(getattr(MissionNode, name), n))
        # Distance guard off: the robot starts next to these goals; the guard has its own tests.
        params = {"strategy": strategy, "proposed.min_goal_distance_m": 0.}
        MissionNode.configure_strategy(n, lambda name, default: params.get(name, default))
        n.machine = MissionMachine(["exit"], strategy=n.strategy)
        n.machine.dispatch(Event(E.SYSTEM_READY, 0.))
        n.machine.dispatch(Event(E.SWEEP_DONE, .1, n.machine.operation_token))
        candidates, _ = n.selector.select(*n.grid, n.robot_xy, 0.)
        self.old, self.new = Goal("initial", candidates[0]), Goal("replacement", candidates[-1])
        n.machine.dispatch(Event(E.GOAL_SELECTED, .2, n.machine.selection_token, {"goal": self.old}))
        n.gain_key = (1, self.old.goal_id, n.machine.nav_token, None)
        self.op = dict(kind="nav", token=n.machine.nav_token, goal=self.old, before=n.selector.begin(self.old.data, *n.grid),
            terminal=False, cancel_requested=False, timeout_reported=False, distance=0., deadline=60.)
        n.operations.append(self.op)
        return n

    def tick(self, n, at, event=None, **data):
        n.clock = at
        if event:
            kind, token = event
            n.enqueue(kind, token, **data)
        MissionNode.tick(n)

    def request(self, n):
        result = AlternativeResult(self.old.goal_id, n.machine.nav_token, 1, 5.2, .01, self.new)
        n.proposed.tick_data = Mock(return_value={"map_seq": 1, "alternative": result})
        self.tick(n, 5.3)
        self.assertEqual(n.goal_switches, 1)
        self.assertTrue(self.op["switch_cancel"])
        self.assertEqual(n.machine.effective_switches, 0)
        self.op["cancel_requested"] = True  # terminal action receipt before measured-stop ACK
        MissionNode.motion_finished(n, self.op, 5, 0)
        self.assertEqual(n.finish_pending, [])
        n.submit.assert_not_called()

    def test_applied_switch_only_cools_and_normal_reselection_counts_once(self):
        n = self.make_node("proposed")
        n.selector.finish = Mock(wraps=n.selector.finish)
        self.request(n)
        n.submit.side_effect = lambda fn, args, done: done(fn(*args))
        self.tick(n, 6.4, (E.CANCEL_ACK, n.machine.cancel_token))
        self.assertEqual(n.machine.effective_switches, 1)
        n.submit.assert_called_once()
        self.assertEqual(n.selector.cooldowns, [(self.old.data.x, self.old.data.y, 36.4)])
        self.assertEqual(n.selector.visits, [])
        n.selector.finish.assert_not_called()
        blocked, _ = n.selector.select(*n.grid, n.robot_xy, 36.39)
        self.assertNotIn(self.old.data, blocked)
        eligible, _ = n.selector.select(*n.grid, n.robot_xy, 36.4)
        self.assertEqual(eligible[0], self.old.data)  # original score and rank
        self.tick(n, 36.4, (E.NAV_FAILED, n.machine.nav_token))
        self.tick(n, 36.6, (E.GOAL_SELECTED, n.machine.selection_token), goal=Goal("fresh_id", eligible[0]))
        self.assertEqual(n.switched_goal_reselections, 1)
        logs = [row for (_, row), _ in n.output.log.call_args_list if isinstance(row, dict)
                and row.get("event") == "switched_goal_reselected"]
        self.assertEqual([row["previous_goal"].goal_id for row in logs], ["initial"])

    def test_cancel_failure_neither_cools_nor_counts_an_effective_switch(self):
        n = self.make_node("proposed")
        self.request(n)
        self.tick(n, 5.5, (E.CANCEL_FAILED, n.machine.cancel_token))
        n.submit.assert_not_called()
        self.assertFalse(n.selector.cooldowns)
        self.assertFalse(n.selector.visits)
        n.pending_save = {"reason": "test", "completed": False}
        n.confirm_attempts = n.goal_count = n.sweep_failures = n.seed = 0
        n.run_id = n.scene = "mock"
        n.register = SimpleNamespace(records=[], missing_ids=["exit"])
        n.provisional_ids = []
        n.association = SimpleNamespace(counts={"exit": 1}, mode="trust_id")
        n.final_stop_verified = False
        n.spawn = n.walls = n.wall_summary_future = None
        n.final_frontier = n.wall_counts = n.wall_reasons = {}
        n.evaluator_contract = lambda: {}
        n.all_terminal = lambda: True
        summary = MissionNode.summary(n, 5.5)
        self.assertEqual((summary["goal_switches"], summary["goal_switch_requests"],
                          summary["effective_goal_switches"], summary["switched_goal_reselections"]), (1, 1, 0, 0))

    def test_sign_cancellation_records_a_failed_visit_for_both_strategies(self):
        for strategy in ("baseline", "proposed"):
            with self.subTest(strategy=strategy):
                n = self.make_node(strategy)
                self.tick(n, 5.3, (E.CANDIDATE, None), target_id="exit")
                n.submit.assert_not_called()  # sign interrupted before the scheduler ran
                self.op["cancel_requested"] = True
                MissionNode.motion_finished(n, self.op, 5, 0)
                n.map_seq += 1
                n.submit.side_effect = lambda fn, args, done: done(fn(*args))
                n.update_finish(6.)
                self.assertEqual([v["succeeded"] for v in n.selector.visits], [False])

    def test_baseline_low_gain_never_schedules_or_logs_alternatives(self):
        n = self.make_node("baseline")
        self.tick(n, 5.3)
        self.assertIsNone(n.proposed)
        n.submit.assert_not_called()
        self.assertEqual(n.goal_switches, 0)
        event = next(row for (stream, row), _ in n.output.log.call_args_list if stream == "events")
        self.assertNotIn("alternative", event.data)
        self.assertNotIn("map_seq", event.data)

    def test_invalid_strategy_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "strategy"):
            self.make_node("unknown")


class LauncherTests(unittest.TestCase):
    def test_strategy_flag_reaches_only_mission_command_and_defaults_to_baseline(self):
        script = Path(__file__).resolve().parents[1] / "scripts/run_live_test.py"
        spec = importlib.util.spec_from_file_location("launcher_for_test", script)
        launcher = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launcher)
        class CommandCaptured(Exception):
            pass
        for flag, expected in (([], "baseline"), (["--strategy", "proposed"], "proposed")):
            with self.subTest(expected=expected), tempfile.TemporaryDirectory() as directory:
                args = [str(script), "--test", "exploration", "--run-id", "command_test", "--log-root", directory, *flag]
                with patch.object(sys, "argv", args), patch.object(launcher, "simulation_copy", return_value=directory), \
                        patch.object(launcher.subprocess, "Popen", side_effect=CommandCaptured), \
                        self.assertRaises(CommandCaptured):
                    launcher.main()
                report = json.loads((Path(directory) / "command_test/test_context.json").read_text())
                mission = report["mission_command"]
                self.assertEqual(mission[mission.index("strategy:=" + expected)-1], "-p")
                self.assertFalse(any(arg.startswith("strategy:=") for arg in report["launch_command"]))
