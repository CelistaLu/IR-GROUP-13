"""Synthetic association -> mission core -> register workflow, without ROS."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from g13_mission.support import Association, ConfirmationEvidence, Observation, core_slot_busy
from mission_control.state_machine import ActionKind as A, Event, EventKind as E, MissionMachine, State
from mission_control.strategies import Goal
from target_register import Confirmation, TargetRegister


class IdentityWorkflowTests(unittest.TestCase):
    def test_class_counts_complete_with_only_generated_csv_ids(self):
        association = Association({'inventory_a': 'VALVE', 'inventory_b': 'VALVE',
                                   'inventory_c': 'EXIT'}, 'class_position')
        register = TargetRegister(association.required, min_valid_detections=3,
                                  required_classes=association.required)
        machine = MissionMachine(association.required)
        now = 0.
        def send(kind, token=None, **data):
            nonlocal now
            now += .1
            return machine.dispatch(Event(kind, now, token, data))
        def associate(observation):
            return association.associate(observation, lambda slot: core_slot_busy(machine, slot, now))
        send(E.SYSTEM_READY)
        send(E.SWEEP_DONE, machine.operation_token)
        send(E.GOAL_SELECTED, machine.selection_token, goal=Goal('synthetic_goal'))
        for label, position, expected in [('VALVE', (0., 0., .5), 'C_VALVE_1'),
                                           ('VALVE', (3., 0., .5), 'C_VALVE_2'),
                                           ('EXIT', (0., 0., .5), 'C_EXIT_1')]:
            def obs(t):
                return Observation(round(t*1e9), t, 'not_an_inventory_id', label,
                                   True, position, f'image_{t:.3f}.png')
            key = associate(obs(now))
            self.assertEqual(key, expected)
            send(E.CANDIDATE, target_id=key, class_label=label, position=position,
                 robot_pose=(0., -1., 0.), fallback_id=None)
            send(E.CANCEL_ACK, machine.cancel_token)  # Synthetic core receipt only.
            send(E.TURN_SKIPPED, machine.operation_token, reason="within_alignment_tolerance")
            evidence = ConfirmationEvidence(key, label, now, now+8.)
            for _ in range(3):
                now = round(now+.1, 8)
                observation = obs(now)
                self.assertTrue(evidence.add(associate(observation), observation, now))
            result = evidence.result()
            self.assertEqual(result['count'], 3)
            step = send(E.CONFIRM_SUCCEEDED, machine.operation_token, evidence=result)
            action = next(a for a in step.actions if a.kind == A.SUBMIT_REGISTRATION)
            x, y, z = result['position']
            accepted = register.register(Confirmation(key, result['count'], True, 'map',
                x, y, now, label, z, result['image_refs'][-1], result['image_refs']))
            self.assertTrue(accepted.accepted)
            association.mark_registered(key, result['position'])
            send(E.REGISTRATION_RESULT, action.token, accepted=True)
            if expected != 'C_EXIT_1':
                self.assertNotEqual(machine.state, State.COMPLETED)
                send(E.GOAL_VALIDATED, machine.validation_token, valid=True)
        self.assertEqual(machine.state, State.COMPLETED)
        self.assertEqual(set(machine.registered_ids), {'C_VALVE_1', 'C_VALVE_2', 'C_EXIT_1'})
        self.assertFalse(register.missing_ids)
        self.assertEqual(associate(obs(now+.1)), 'C_EXIT_1')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'targets.csv'
            register.save_csv(path)
            with path.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual({r['target_id'] for r in rows}, {'C_VALVE_1', 'C_VALVE_2', 'C_EXIT_1'})
            self.assertFalse(any('inventory_' in r['target_id'] for r in rows))

    def test_noisy_first_sighting_costs_one_attempt_not_a_slot(self):
        """Far noisy estimate P' triggers C_VALVE_1; close views of the SAME board
        at P (0.75 m away) cannot feed that attempt, so it fails.
        The board is then confirmed once as C_VALVE_2, and the second board
        still gets C_VALVE_1 after its brief association hold. No duplicate registration."""
        association = Association({'truth_a': 'VALVE', 'truth_b': 'VALVE'}, 'class_position', hold_s=3.)
        machine = MissionMachine(association.required)
        clock = [0.]
        def send(kind, token=None, **data):
            clock[0] = round(clock[0] + .1, 6)
            return machine.dispatch(Event(kind, clock[0], token, data))
        def see(position):
            clock[0] = round(clock[0] + .1, 6)
            t = clock[0]
            obs = Observation(round(t*1e9), t, 'fixed_detector_id', 'VALVE', True, position, f'{t:.1f}.png')
            return obs, association.associate(obs, lambda slot: core_slot_busy(machine, slot, t))
        def confirm(key, position, trigger_position=None):
            send(E.CANDIDATE, target_id=key, class_label='VALVE', position=trigger_position or position,
                 robot_pose=(0., -1., 0.), fallback_id=None)
            self.assertEqual(machine.candidate, key)
            send(E.CANCEL_ACK, machine.cancel_token)
            send(E.TURN_SKIPPED, machine.operation_token)
            self.assertEqual(machine.state, State.CONFIRM)
            evidence = ConfirmationEvidence(key, 'VALVE', clock[0], clock[0]+8.)
            added = []
            for _ in range(3):
                obs, got = see(position)
                added.append(evidence.add(got, obs, clock[0]))
            return evidence, added

        noisy, board_a, board_b = (0., 0., .5), (.75, 0., .5), (.75, 3.5, .5)
        send(E.SYSTEM_READY)
        send(E.SWEEP_DONE, machine.operation_token)
        send(E.GOAL_SELECTED, machine.selection_token, goal=Goal('goal'))

        _, first = see(noisy)
        self.assertEqual(first, 'C_VALVE_1')
        evidence, added = confirm(first, board_a, noisy)
        self.assertEqual(added, [False, False, False])  # Close views map to C_VALVE_2.
        send(E.CONFIRM_FAILED, machine.operation_token)
        send(E.TURN_SKIPPED, machine.operation_token, reason="full_sign_would_not_fit")
        self.assertFalse(core_slot_busy(machine, 'C_VALVE_1', clock[0]))
        send(E.GOAL_VALIDATED, machine.validation_token, valid=True)

        _, key_a = see(board_a)
        self.assertEqual(key_a, 'C_VALVE_2')
        evidence, added = confirm(key_a, board_a)
        self.assertEqual(added, [True, True, True])
        result = evidence.result()
        step = send(E.CONFIRM_SUCCEEDED, machine.operation_token, evidence=result)
        token = next(a.token for a in step.actions if a.kind == A.SUBMIT_REGISTRATION)
        association.mark_registered(key_a, result['position'])
        send(E.REGISTRATION_RESULT, token, accepted=True)
        send(E.GOAL_VALIDATED, machine.validation_token, valid=True)

        _, during_cooldown = see(board_b)
        self.assertIsNone(during_cooldown)
        self.assertEqual(association.last_reason, 'class_quota_reached')

        clock[0] += association.hold_s  # Failed positions are tracked independently of this slot.
        _, key_b = see(board_b)
        self.assertEqual(key_b, 'C_VALVE_1')
        evidence, added = confirm(key_b, board_b)
        self.assertEqual(added, [True, True, True])
        result = evidence.result()
        step = send(E.CONFIRM_SUCCEEDED, machine.operation_token, evidence=result)
        token = next(a.token for a in step.actions if a.kind == A.SUBMIT_REGISTRATION)
        association.mark_registered(key_b, result['position'])
        send(E.REGISTRATION_RESULT, token, accepted=True)

        self.assertEqual(machine.state, State.COMPLETED)
        self.assertEqual(association.instances, {'C_VALVE_2': ('VALVE', board_a),
                                                 'C_VALVE_1': ('VALVE', board_b)})
        _, revisit = see((.8, 0., .5))
        self.assertEqual(revisit, 'C_VALVE_2')  # Registered board: ignored by the node.

    def test_core_slot_busy_tracks_turn_confirmation_and_receipt(self):
        machine = MissionMachine(('C_EXIT_1',))
        now = [0.]
        def send(kind, token=None, **data):
            now[0] = round(now[0] + .1, 6)
            return machine.dispatch(Event(kind, now[0], token, data))
        busy = lambda: core_slot_busy(machine, 'C_EXIT_1', now[0])
        self.assertFalse(core_slot_busy(None, 'C_EXIT_1', 0.))
        send(E.SYSTEM_READY)
        send(E.SWEEP_DONE, machine.operation_token)
        send(E.GOAL_SELECTED, machine.selection_token, goal=Goal('goal'))
        self.assertFalse(busy())
        send(E.CANDIDATE, target_id='C_EXIT_1', class_label='EXIT', position=(1., 0., .5),
             robot_pose=(0., 0., 0.), fallback_id=None)
        self.assertTrue(busy())  # Waiting for the cancel barrier.
        send(E.CANCEL_ACK, machine.cancel_token)
        self.assertTrue(busy())  # Turning.
        send(E.TURN_DONE, machine.operation_token)
        self.assertTrue(busy())  # Braking after the turn.
        send(E.CANCEL_ACK, machine.cancel_token)
        self.assertTrue(busy())  # Confirming.
        send(E.CONFIRM_FAILED, machine.operation_token)
        self.assertTrue(busy())  # Retry turn still holds the candidate.
        send(E.TURN_SKIPPED, machine.operation_token)
        self.assertFalse(busy())
        send(E.GOAL_VALIDATED, machine.validation_token, valid=True)
        # A different physical sign can reclaim the same quota immediately.
        send(E.CANDIDATE, target_id='C_EXIT_1', class_label='EXIT', position=(3., 0., .5),
             robot_pose=(0., 0., 0.), fallback_id=None)
        send(E.CANCEL_ACK, machine.cancel_token)
        send(E.TURN_SKIPPED, machine.operation_token)
        step = send(E.CONFIRM_SUCCEEDED, machine.operation_token, evidence={})
        token = next(a.token for a in step.actions if a.kind == A.SUBMIT_REGISTRATION)
        self.assertTrue(busy())  # Registration receipt pending.
        send(E.REGISTRATION_RESULT, token, accepted=True)
        self.assertFalse(busy())
        self.assertEqual(machine.state, State.COMPLETED)
