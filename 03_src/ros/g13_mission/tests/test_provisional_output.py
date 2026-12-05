"""Run the terminal node tick and background disk writer with synthetic confirmation evidence."""
import csv
import json
from pathlib import Path
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock

from g13_mission.localization_guard import LocalizationGuard
from g13_mission.node import MissionNode
from g13_mission.output import Output
from g13_mission.slam_jump import SE2
from g13_mission.support import Association
from g13_mission_logic.sign_motion import SignAttempts
from g13_mission_logic.state_machine import ActionKind as A, Event, EventKind as E, MissionMachine
from g13_target_register import TargetRegister


class ProvisionalOutputTests(unittest.TestCase):
    def test_budget_tick_writes_fallback_and_keeps_actual_termination_reason(self):
        self.check_budget_output(unsettled_jump=False)

    def test_fallback_uses_last_observed_map_transform_when_budget_expires_before_jump_settles(self):
        self.check_budget_output(unsettled_jump=True)

    def check_budget_output(self, unsettled_jump):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp) / "run"
            output = Output(directory)
            association = Association({"truth_exit": "EXIT"}, "class_position")
            machine = MissionMachine(association.required, attempts=SignAttempts(max_range_m=2.5, max_far_attempts=4))
            register = TargetRegister(association.required, min_valid_detections=3, required_classes=association.required)
            key, pose, position = "C_EXIT_1", (0., 0., 0.), (4., 0., .3)
            node = SimpleNamespace(machine=machine, config=machine.config, association=association, register=register,
                output=output, localization=LocalizationGuard(lambda name, default: default), provisional_ids=[],
                run_id="test", strategy_name="baseline", scene="branch", spawn={}, seed=0, robot_pose=pose,
                robot_xy=pose[:2], events=[], done=False, last_now=0., last_telemetry=-1., pending_save=None,
                save_future=None, health=Mock(), health_was_stale=False, shutdown_requested=False, confirm=None,
                proposed=None, grid=None, gain_key=None, current_gain=None, wall_gain=None, operations=[],
                goal_switches=0, confirm_attempts=1, goal_count=0, sweep_failures=0, distance=0., walls=None,
                wall_counts={}, wall_reasons={}, wall_summary_future=None, final_frontier={}, stop=Mock())
            for name in ("enqueue", "execute", "summary", "all_terminal", "evaluator_contract"):
                setattr(node, name, MethodType(getattr(MissionNode, name), node))
            for name in ("begin_stop", "refresh_tf", "pump_jobs", "update_finish", "update_plans", "update_cancel",
                         "update_wall_coverage", "update_gain", "publish_state", "publish_markers", "get_logger"):
                setattr(node, name, Mock())
            node.health.reasons.return_value = []
            node.stop.since, node.stop.last = 598., 600.
            node.stop.stopped.return_value = True
            try:
                machine.dispatch(Event(E.SYSTEM_READY, 0.))
                machine.dispatch(Event(E.CANDIDATE, .1, data=dict(target_id=key, class_label="EXIT",
                    position=position, robot_pose=pose, fallback_id=None)))
                machine.dispatch(Event(E.CANCEL_ACK, .2, machine.cancel_token))
                machine.dispatch(Event(E.TURN_SKIPPED, .3, machine.operation_token))
                node.now = lambda: 1.
                evidence = dict(position=position, class_label="EXIT", count=3, transform_valid=True,
                                confirmed_at=1., image_refs=("1.png", "2.png", "3.png"))
                step = machine.dispatch(Event(E.CONFIRM_SUCCEEDED, 1., machine.operation_token, {"evidence": evidence}))
                node.execute(next(action for action in step.actions if action.kind == A.STORE_PROVISIONAL))
                self.assertFalse(register.records)
                self.assertNotIn(key, association.registered)

                if unsettled_jump:
                    node.localization.observe(node, 598., SE2(0., 0., 0.))
                    node.localization.observe(node, 599., SE2(1., 0., 0.))
                    node.localization.observe(node, 599.5, SE2(1.2, 0., 0.))
                    self.assertIsNotNone(node.localization.detector.active)
                node.now = lambda: machine.config.mission_budget_s
                MissionNode.tick(node)
                node.save_future.result()
            finally:
                output.close()
            targets = json.loads((directory / "targets.json").read_text())
            record, = targets["records"]
            self.assertTrue(targets["runtime_complete"])
            self.assertEqual((record["target_id"], record["confirm_source"], record["confirm_distance_m"]),
                             (key, "far_fallback", 4.))
            self.assertEqual(record["localization_epoch"], int(unsettled_jump))
            self.assertEqual(record["x"], 5.2 if unsettled_jump else 4.)
            self.assertEqual((record["first_confirmed_at"], record["image_refs"]), (1., list(evidence["image_refs"])))
            summary = json.loads((directory / "summary.json").read_text())
            self.assertEqual((summary["termination_reason"], summary["completed"]), ("time_budget", False))
            self.assertEqual((summary["provisional_count"], summary["provisional_ids"]), (1, [key]))
            self.assertEqual((summary["far_fallback_count"], summary["far_fallback_ids"]), (1, [key]))
            self.assertEqual(summary["registered_ids"], [key])
            self.assertFalse(summary["output_errors"])
            with (directory / "targets.csv").open(newline="") as stream:
                row, = csv.DictReader(stream)
            self.assertEqual((row["target_id"], float(row["stamp"]), row["image_ref"]), (key, 1., "3.png"))
            rows = [json.loads(line) for line in (directory / "nav_goals.jsonl").read_text().splitlines()]
            self.assertEqual([r["event"] for r in rows], ["provisional_stored", "far_fallback_registered", "final_stop_check"])
            self.assertEqual(rows[1]["active_jump_corrected"], unsettled_jump)
            self.assertEqual(rows[1]["position"], [record["x"], record["y"], record["z"]])
