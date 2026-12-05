"""Command construction and continuous empty-ID observations without a running simulator."""
from contextlib import redirect_stderr, redirect_stdout
from importlib.util import module_from_spec, spec_from_file_location
import io
import json
from pathlib import Path
import sys
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from g13_interfaces.msg import MappedObservation
from g13_mission.node import MissionNode
from g13_mission.localization_guard import LocalizationGuard
from g13_mission.support import Association
from g13_mission_logic.state_machine import ActionKind as A, Event, EventKind as E, MissionMachine, State
from g13_mission_logic.strategies import Goal


SCRIPT = Path(__file__).resolve().parents[1]/'scripts/run_live_test.py'
SPEC = spec_from_file_location('continuous_test_launcher', SCRIPT)
launcher = module_from_spec(SPEC)
SPEC.loader.exec_module(launcher)
ROOT = SCRIPT.parents[4]
INTEGRATION = ROOT/'06_experiments/mission_integration_20261124'
B = INTEGRATION/'members/yuxuan_lu/localization'


class DetectorCommandTests(unittest.TestCase):
    def search_commands(self, directory, scene, flags):
        run_id = 'command_only_regression'
        logs = Path(directory)/run_id
        argv = [str(SCRIPT), '--run-id', run_id, '--scene', scene, '--test', 'search',
                '--log-root', directory, *flags]
        with patch.object(sys, 'argv', argv), redirect_stdout(io.StringIO()), \
                patch.object(launcher, 'simulation_copy', side_effect=lambda source, dest: dest), \
                patch('ament_index_python.packages.get_package_share_directory', return_value=str(B/'src/g13_localization')), \
                patch.object(launcher, 'stop'), patch.object(launcher.subprocess, 'Popen') as spawn:
            spawn.return_value.poll.return_value = 0
            launcher.main()
        context = json.loads((logs/'test_context.json').read_text())
        result = json.loads((logs/'test_result.json').read_text())
        self.assertEqual(context, {k: result[k] for k in context})
        self.assertEqual([call.args[0] for call in spawn.call_args_list],
                         [context['launch_command'], context['mission_command'], *context['detector_commands'].values()])
        return context, logs

    def test_legacy_search_retains_placeholder_commands_and_metadata(self):
        for scene, flags, ids in (('branch', [], ('sign_exit', 'sign_valve', 'sign_electric')),
                                  ('loop', ['--detector', 'legacy'], ('loop_sign_exit_00', 'loop_sign_valve_02', 'loop_sign_electric_04')),
                                  ('blocked', ['--detector', 'legacy'], ('loop_sign_exit_00', 'loop_sign_valve_02', 'loop_sign_electric_04'))):
            with self.subTest(scene=scene), tempfile.TemporaryDirectory() as temp:
                report, logs = self.search_commands(temp, scene, flags)
                expected = {}
                placeholders = dict(zip(('EXIT', 'VALVE', 'ELECTRIC'), ids))
                for label, target in placeholders.items():
                    expected['detector_'+label.lower()] = [sys.executable,
                        str(INTEGRATION/'a_live/members/sheng_lin/simulation/vision/sign_detection_node.py'), '--ros-args',
                        '-r', '__node:=sign_detector_'+label.lower(), '-p', 'use_sim_time:=true',
                        '-p', 'target_id:='+target, '-p', 'expected_class:='+label,
                        '-p', 'evidence_dir:='+str(logs/'images'/label.lower())]
                self.assertEqual(report['detector_commands'], expected)
                self.assertEqual(report['detector_placeholder_ids'], placeholders)
                self.assertEqual(report['detector_id_semantics'],
                    'Manual inventory placeholders, not visually recognized identities; C class_position ignores them.')
                script = B/'scripts/start_with_a.sh'
                self.assertEqual(report['launch_command'], ['bash', '-c', script.read_text(), str(script), 'scenario:='+scene,
                    'navigation:=true', 'record:=true', 'rviz:=false', 'run_id:='+logs.name,
                    'output_root:='+str(logs/'b_telemetry'), 'simulation_dir:='+str(logs/'simulation')])
                self.assertNotIn('allow_class_only_detections', report)
                self.assertNotIn('detector_mode', report)

    def test_continuous_search_uses_one_unfiltered_detector_and_class_only_mapper(self):
        with tempfile.TemporaryDirectory() as temp:
            report, logs = self.search_commands(temp, 'branch', ['--detector', 'continuous'])
        self.assertEqual(report['detector_commands'], {'detector_continuous': [sys.executable,
            str(INTEGRATION/'a_live_continuous/members/sheng_lin/simulation/vision/sign_detection_node.py'), '--ros-args',
            '-p', 'use_sim_time:=true', '-p', 'evidence_dir:='+str(logs/'images')]})
        # B 60116ee accepts empty IDs by default: no class-only switch, no local B patch.
        script = B/'scripts/start_with_a.sh'
        self.assertEqual(report['launch_command'], ['bash', '-c', script.read_text(), str(script), 'scenario:=branch',
            'navigation:=true', 'record:=true', 'rviz:=false', 'run_id:='+logs.name,
            'output_root:='+str(logs/'b_telemetry'), 'simulation_dir:='+str(logs/'simulation')])
        self.assertFalse(any('allow_class_only' in part for part in report['mission_command']))
        self.assertNotIn('allow_class_only_detections', report)
        self.assertNotIn('b_local_changes', report)
        self.assertEqual(report['detector_revision'], '18ed6ef')
        self.assertEqual(report['teammate_source_versions'], {
            '.': '60116eed03f242f57ea114999730e0f89f1ab53d',
            'a_live': '6306b80a61f9e86d7f803a6d7b9be2dfcb774863',
            'a_live_continuous': '18ed6efe2099808f5b1ee6701513974aa84a7e07'})
        self.assertNotIn('detector_placeholder_ids', report)

    def test_continuous_requires_search_and_class_position(self):
        for extra in (['--test', 'exploration'], ['--test', 'mvp'], ['--test', 'fault'],
                      ['--test', 'search', '--association-mode', 'trust_id']):
            with self.subTest(extra=extra), redirect_stderr(io.StringIO()), \
                    patch.object(sys, 'argv', [str(SCRIPT), '--run-id', 'invalid', '--detector', 'continuous', *extra]), \
                    self.assertRaises(SystemExit) as error:
                launcher.main()
            self.assertEqual(error.exception.code, 2)


class PinnedBAnonymousDetectionTests(unittest.TestCase):
    """The continuous entry passes no class-only switch; the pinned B mapper must accept empty IDs itself."""
    def test_installed_b_accepts_empty_ids_only_for_scene_classes(self):
        import yaml
        from g13_localization.core import validate_detection
        required = yaml.safe_load((B/'src/g13_localization/config/scenarios.yaml').read_text())['blocked']['targets']
        valid = dict(stamp=10, now=10.2, frame='optical', position=[0, 0, 2], orientation=[0, 0, 0, 1],
                     error=1., image_ref='frames/1.png', valid=True, required=required, optical_frame='optical')
        for label in sorted(set(required.values())):
            with self.subTest(label=label):
                validate_detection(target_id='', class_label=label, **valid)
        for target_id, label in (('', 'UNKNOWN'), ('C_EXIT_1', 'EXIT')):
            with self.subTest(target_id=target_id, label=label), self.assertRaisesRegex(ValueError, 'unexpected_target_or_class'):
                validate_detection(target_id=target_id, class_label=label, **valid)


class EmptyIdObservationTests(unittest.TestCase):
    def test_empty_id_associates_triggers_and_supplies_distinct_confirmation_frames(self):
        association = Association({'inventory_exit': 'EXIT'}, 'class_position')
        machine = MissionMachine(association.required)
        node = SimpleNamespace(machine=machine, attempts=machine.attempts, association=association, output=Mock(),
            events=[], robot_pose=(0., 0., 0.), confirm=None, confirm_attempts=0,
            log_confirm_heading=Mock(), minimum=3, spread=.3, grid=None, max_incidence=60.,
            camera_x=.064, camera_y=-.047)
        node.confirmed_nearby = MethodType(MissionNode.confirmed_nearby, node)
        node.view_incidence = MethodType(MissionNode.view_incidence, node)
        node.now = lambda: node.clock
        node.localization = LocalizationGuard(lambda name, default: default)
        node.enqueue = lambda kind, token=None, **data: node.events.append(Event(kind, node.clock, token, data))
        def see(stamp):
            node.clock = stamp
            msg = MappedObservation()
            msg.target_id, msg.class_label, msg.valid = '', 'EXIT', True
            msg.header.frame_id = 'map'
            msg.observation_header.frame_id = 'inspection_camera_optical_frame'
            msg.header.stamp.sec = stamp
            msg.observation_header.stamp = msg.header.stamp
            msg.map_pose.position.x, msg.map_pose.position.z = 1., .5
            msg.image_ref = f'{stamp}_000000000.png'
            MissionNode.on_observation(node, msg)

        machine.dispatch(Event(E.SYSTEM_READY, .1))
        machine.dispatch(Event(E.SWEEP_DONE, .2, machine.operation_token))
        machine.dispatch(Event(E.GOAL_SELECTED, .3, machine.selection_token, {'goal': Goal('frontier')}))
        see(1)
        trigger, = node.events
        node.events.clear()
        self.assertEqual((trigger.kind, trigger.data['target_id'], trigger.data['fallback_id']),
                         (E.CANDIDATE, 'C_EXIT_1', None))
        machine.dispatch(trigger)
        machine.dispatch(Event(E.CANCEL_ACK, 1.1, machine.cancel_token))
        node.clock = 1.2
        step = machine.dispatch(Event(E.TURN_SKIPPED, node.clock, machine.operation_token))
        self.assertEqual(machine.state, State.CONFIRM)
        MissionNode.execute(node, next(a for a in step.actions if a.kind == A.START_CONFIRM))
        for stamp in (2, 3, 4):
            see(stamp)
        confirmed, = node.events
        self.assertEqual(confirmed.kind, E.CONFIRM_SUCCEEDED)
        evidence = confirmed.data['evidence']
        self.assertEqual((evidence['target_id'], evidence['count'], evidence['position']), ('C_EXIT_1', 3, (1., 0., .5)))
        self.assertEqual(evidence['image_stamps_ns'], (2000000000, 3000000000, 4000000000))
        self.assertIn(A.SUBMIT_REGISTRATION, [a.kind for a in machine.dispatch(confirmed).actions])
