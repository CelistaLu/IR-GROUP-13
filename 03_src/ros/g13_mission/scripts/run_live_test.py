#!/usr/bin/env python3
"""Run one authorized live test in an isolated ROS domain; preserve every attempt.

Truth/fixture placement is test setup only, never sent to C or A/B perception.
This harness never publishes cmd_vel or fabricated perception/odometry.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET


ASSOCIATION_TRACE = r'''
# Read-only profiling of the installed implementation; no callbacks, results,
# parameters or association state are replaced. Only the search test uses it.
import dataclasses, json, sys, time
from g13_mission.support import Association
from g13_mission.node import main
stream = open(sys.argv.pop(1), 'x', buffering=1)
sys.argv[0] = 'mission_node'
codes = {Association.associate.__code__: 'associate',
         Association.mark_registered.__code__: 'mark_registered'}
def trace(frame, event, result):
    if event != 'return' or frame.f_code not in codes:
        return
    local = frame.f_locals
    obj = local['self']
    row = dict(event=codes[frame.f_code], monotonic_s=time.monotonic(),
               result=result, reason=obj.last_reason, holds=obj.holds,
               instances=obj.instances, registered=sorted(obj.registered))
    if 'obs' in local:
        row['observation'] = dataclasses.asdict(local['obs'])
    else:
        row.update(key=local['key'], position=local['position'])
    stream.write(json.dumps(row)+'\n')
sys.setprofile(trace)
try:
    main()
finally:
    sys.setprofile(None)
    stream.close()
'''


def stop(process, label, report):
    if process is None:
        return
    # Always signal this task's process group, including children left by ros2 run.
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=25)
    except subprocess.TimeoutExpired:
        report.setdefault('forced_shutdown', []).append(label)
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def simulation_copy(source, destination):
    """Keep B's scenario intact. Replace only the scalar consumed by Nav2 Spin."""
    import yaml

    shutil.copytree(source, destination)
    config = destination / 'config/tb3_demo.yaml'
    original = config.read_bytes().decode('utf-8')
    params = yaml.compose(original)
    for key in ('behavior_server', 'ros__parameters', 'max_rotational_vel'):
        params, = [value for name, value in params.value if name.value == key]
    modified = original[:params.start_mark.index] + '0.5' + original[params.end_mark.index:]
    expected = yaml.safe_load(original)
    expected['behavior_server']['ros__parameters']['max_rotational_vel'] = .5
    if yaml.safe_load(modified) != expected:
        raise ValueError('Spin override changed other simulation settings')
    config.write_bytes(modified.encode('utf-8'))
    return destination


def record_command(logs):
    return ['ros2', 'bag', 'record', '--storage', 'mcap', '--storage-preset-profile', 'zstd_fast',
            '--disable-keyboard-controls', '--output', str(logs/'slam_inputs'),
            '--topics', '/scan', '/tf', '/tf_static', '/clock', '/odom']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--test', choices=['exploration', 'mvp', 'fault', 'search'], required=True)
    parser.add_argument('--scene', choices=['branch', 'loop', 'blocked'], default='branch')
    parser.add_argument('--strategy', choices=['baseline', 'proposed'], default='baseline')
    parser.add_argument('--detector', choices=['legacy', 'continuous'], default='legacy')
    parser.add_argument('--association-mode', choices=['trust_id', 'class_position'])
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--domain', type=int, default=183)
    parser.add_argument('--slam-params-file', type=Path)
    parser.add_argument('--record-slam-inputs', action='store_true')
    parser.add_argument('--log-root', type=Path, help='Parent directory for per-run test logs')
    parser.add_argument('--motion-validation', action='store_true',
                        help='Search motion/coverage trial; record commands and score motion separately from IDs')
    parser.add_argument('--no-wall-view', action='store_true',
                        help='Disable the camera wall-view phase (wall.enabled:=false); other motion changes stay on')
    parser.add_argument('--wall-limit', type=float, default=1200.)
    args = parser.parse_args()
    if args.detector == 'continuous' and args.test != 'search':
        parser.error('--detector continuous requires --test search with class_position')
    if args.test == 'search' and args.association_mode == 'trust_id':
        parser.error('--test search requires class_position (the default for search)')
    if args.motion_validation and args.test != 'search':
        parser.error('--motion-validation is a search trial')
    association_mode = args.association_mode or ('class_position' if args.test == 'search' else None)
    c_root = Path(__file__).resolve().parents[4]
    integration = c_root/'06_experiments/mission_integration_20261124'
    workspace = integration/'members/yuxuan_lu/localization'
    sim = integration/'members/sheng_lin/simulation'
    a_tree = 'a_live_continuous' if args.detector == 'continuous' else 'a_live'
    a_sim = integration/a_tree/'members/sheng_lin/simulation'
    logs = (args.log_root or c_root/'05_validation/results/mission_node_20261124').resolve()/args.run_id
    logs.mkdir(parents=True, exist_ok=False)
    results = c_root/'results'
    if (results/args.run_id).exists():
        raise ValueError('Refusing to overwrite an existing mission run')
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
               GZ_PARTITION='c_mission_'+args.run_id, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1',
               LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='2')
    report = {'test': args.test, 'run_id': args.run_id, 'status': 'failed',
              'domain': args.domain, 'partition': env['GZ_PARTITION'], 'runtime_truth': False}
    detector_commands = []
    sim = simulation_copy(sim, logs / ('single_exit_fixture' if args.test == 'mvp' else 'simulation'))
    report['simulation_dir'] = str(sim)
    report['test_spin_max_rad_s'] = .5
    report['wall_view_requested'] = not args.no_wall_view
    if args.test == 'search':
        import yaml
        from ament_index_python.packages import get_package_share_directory
        inventory_path = Path(get_package_share_directory('g13_localization'))/'config/scenarios.yaml'
        inventory = yaml.safe_load(inventory_path.read_text())[args.scene]['targets']
        counts = Counter(inventory.values())
        report.update(scene=args.scene, association_mode=association_mode,
                      inventory_path=str(inventory_path), required_class_counts=dict(counts),
                      expected_registered_ids=sorted(f'C_{label}_{i}' for label, count in counts.items()
                                                     for i in range(1, count+1)))
        if args.detector == 'continuous':
            report.update(detector_mode='continuous', detector_revision='18ed6ef',
                          b_local_changes={'base_revision': 'f688e69',
                                           'document': str(c_root.parents[1]/'B_local_changes_20261130.md')},
                          allow_class_only_detections=True,
                          detector_id_semantics='target_id is empty. C assigns identities from class and mapped position.')
            detector_commands.append(('detector_continuous',
                [sys.executable, str(a_sim/'vision/sign_detection_node.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', 'evidence_dir:='+str(logs/'images')]))
        else:
            report['detector_id_semantics'] = 'Manual inventory placeholders, not visually recognized identities; C class_position ignores them.'
            loop_ids = {'EXIT': 'loop_sign_exit_00', 'VALVE': 'loop_sign_valve_02', 'ELECTRIC': 'loop_sign_electric_04'}
            # B's blocked world keeps the loop boards and adds three obstacles.
            placeholders = {'branch': {'EXIT': 'sign_exit', 'VALVE': 'sign_valve', 'ELECTRIC': 'sign_electric'},
                            'loop': loop_ids, 'blocked': loop_ids}
            report['detector_placeholder_ids'] = placeholders[args.scene]
            for label, placeholder in placeholders[args.scene].items():
                assert inventory[placeholder] == label
                detector_commands.append(('detector_'+label.lower(),
                    [sys.executable, str(a_sim/'vision/sign_detection_node.py'), '--ros-args',
                     '-r', '__node:=sign_detector_'+label.lower(),
                     '-p', 'use_sim_time:=true', '-p', 'target_id:='+placeholder, '-p', 'expected_class:='+label,
                     '-p', 'evidence_dir:='+str(logs/'images'/label.lower())]))
        report['detector_commands'] = dict(detector_commands)
    if args.test == 'mvp':
        world = sim/'config/underground_branch_signs.sdf.xacro'
        tree = ET.parse(world)
        world_element = tree.getroot().find('world')
        for model in list(world_element.findall('model')):
            if model.get('name') in ('sign_valve', 'sign_electric'):
                world_element.remove(model)
        world_element.find("model[@name='sign_exit']/pose").text = '-0.8 0.12 0.34 0 0 '+str(math.pi+.45)
        ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
        tree.write(world, encoding='utf-8', xml_declaration=True)
        report['fixture'] = {'source': 'B documented live single-board handoff placement',
            'exit_pose': [-.8, .12, .34, 0., 0., math.pi+.45], 'manual_id': 'sign_exit',
            'scope': 'controlled single-EXIT live fixture, not original-map identity or robustness validation'}
    # B committed CRLF shell text. Execute its LF-normalized text with the
    # ORIGINAL $0 so dirname/cwd semantics stay intact; never edit B's file.
    b_launcher = workspace/'scripts/start_with_a.sh'
    launch_text = b_launcher.read_text()
    (logs/'b_launcher_executed.sh').write_text(launch_text)
    launch_cmd = ['bash', '-c', launch_text, str(b_launcher), 'scenario:='+args.scene, 'navigation:=true',
                  'record:=true', 'rviz:=false', 'run_id:='+args.run_id,
                  'output_root:='+str(logs/'b_telemetry'), 'simulation_dir:='+str(sim)]
    if args.detector == 'continuous':
        launch_cmd.append('allow_class_only_detections:=true')
    mission_cmd = ['ros2', 'run', 'g13_mission', 'mission_node', '--ros-args',
                   '--params-file', str(c_root/'03_src/ros/g13_mission/config/mission.yaml'),
                   '-p', 'run_id:='+args.run_id, '-p', 'output_root:='+str(results), '-p', 'scene:='+args.scene,
                   '-p', 'strategy:='+args.strategy]
    if association_mode is not None:
        mission_cmd += ['-p', 'association_mode:='+association_mode]
    if args.slam_params_file:
        launch_cmd.append('slam_params_file:='+str(args.slam_params_file.resolve()))
        mission_cmd += ['-p', 'slam_params_file:='+str(args.slam_params_file.resolve())]
    if args.no_wall_view:
        mission_cmd += ['-p', 'wall.enabled:=false']
    if args.test == 'mvp':
        mission_cmd += ['-p', 'required_target_ids:=[sign_exit]']
    if args.test == 'fault':
        mission_cmd += ['-r', '/inspection_camera/image:=/mission_test/camera']
    if args.test == 'search':
        report['mission_ros_command_without_trace'] = list(mission_cmd)
        mission_cmd = [sys.executable, '-c', ASSOCIATION_TRACE,
                       str(logs/'association_trace.jsonl'), *mission_cmd[4:]]
        report['association_trace_method'] = 'Read-only sys.setprofile on installed Association return events; no runtime logic changes.'
    report['launch_command'], report['mission_command'] = launch_cmd, mission_cmd
    if args.record_slam_inputs:
        report['slam_record_command'] = record_command(logs)
    report['mission_source_sha256'] = {str(p.relative_to(c_root)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (c_root/'03_src').rglob('*.py') if '__pycache__' not in str(p)}
    (logs/'test_context.json').write_text(json.dumps(report, indent=2))
    processes = []
    streams = []
    def start(label, command, cwd=workspace):
        stream = (logs/(label+'.log')).open('w')
        streams.append(stream)
        process = subprocess.Popen(command, cwd=cwd, env=env, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((label, process))
        return process
    try:
        recorder = observer = None
        if args.record_slam_inputs:
            recorder = start('slam_bag_record', report['slam_record_command'])
            observer_cmd = [sys.executable, str(Path(__file__).with_name('slam_observer.py')), '--logs', str(logs)]
            if args.slam_params_file:
                observer_cmd += ['--params', str(args.slam_params_file.resolve())]
            observer = start('slam_observer', observer_cmd)
        if args.motion_validation:
            start('motion_samples', [sys.executable, str(Path(__file__).with_name('record_motion_samples.py')),
                                    str(logs/'motion_samples.csv')])
        launch = start('launch', launch_cmd)
        if args.test == 'fault':
            start('camera_gate', [sys.executable, str(Path(__file__).with_name('camera_fault.py')),
                                 '--output', str(logs/'camera_fault.jsonl')])
        mission = start('mission', mission_cmd)
        if args.test == 'mvp':
            start('detector', [sys.executable, str(a_sim/'vision/sign_detection_node.py'), '--ros-args',
                '-p', 'use_sim_time:=true', '-p', 'target_id:=sign_exit', '-p', 'expected_class:=EXIT',
                '-p', 'evidence_dir:='+str(logs/'images')], a_sim)
        for label, command in detector_commands:
            start(label, command, a_sim)
        start_wall = time.monotonic()
        parameters_started = False
        fault_stopping = False
        while mission.poll() is None and time.monotonic()-start_wall < args.wall_limit:
            if not parameters_started and time.monotonic()-start_wall > 8:
                parameters_started = True
                if not args.record_slam_inputs:
                    start('slam_actual_params', ['ros2', 'param', 'dump', '/slam_toolbox'])
                start('spin_actual_params', ['ros2', 'param', 'dump', '/behavior_server'])
                start('selected_actual_params', [sys.executable,
                    str(Path(__file__).with_name('snapshot_parameters.py')),
                    '--output', str(logs/'selected_actual_params.json')] +
                    (['--only-selected'] if args.record_slam_inputs else []))
            if args.test == 'fault' and (logs/'camera_fault.json').exists() and not fault_stopping:
                # Allow genuine motion to resume before the bounded fault test ends.
                if not report.get('recovery_observed_wall'):
                    report['recovery_observed_wall'] = time.monotonic()-start_wall
                elif time.monotonic()-start_wall-report['recovery_observed_wall'] > 8:
                    os.killpg(mission.pid, signal.SIGINT)
                    fault_stopping = True
            if launch.poll() is not None:
                report['launcher_exit'] = launch.returncode
                break
            if recorder is not None and (recorder.poll() is not None or observer.poll() is not None):
                report['slam_measurement_exit'] = {'bag': recorder.poll(), 'observer': observer.poll()}
                break
            time.sleep(.5)  # Harness only, never a ROS callback.
        report['elapsed_wall_s'] = time.monotonic()-start_wall
        report['mission_exit_before_cleanup'] = mission.poll()
        if mission.poll() is None:
            report['harness_timeout_or_launcher_exit'] = True
        stop(mission, 'mission', report)
        if observer is not None and observer.poll() is None:
            (logs/'finish_slam_observer').touch()
            try:
                observer.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                report['observer_shutdown_timeout'] = True
        # Close the bag before Gazebo and /clock stop. rosbag2 writes its metadata on SIGINT.
        if recorder is not None:
            stop(recorder, 'slam_bag_record', report)
    finally:
        for label, process in reversed(processes):
            stop(process, label, report)
        for stream in streams:
            stream.close()
    summary_path = results/args.run_id/'summary.json'
    if summary_path.exists():
        report['summary'] = json.loads(summary_path.read_text())
        summary = report['summary']
        if args.test == 'exploration':
            passed = summary['termination_reason'] == 'exploration_exhausted_incomplete' and summary['verified_stop']
        elif args.test == 'mvp':
            passed = summary['completed'] and summary['registered_ids'] == ['sign_exit'] and summary['verified_stop']
        elif args.test == 'search':
            report['inventory_complete'] = sorted(summary['registered_ids']) == report['expected_registered_ids']
            if args.motion_validation:
                report['harness_criterion'] = 'Normal or budget termination and verified stop. Motion and coverage are evaluated separately.'
                passed = summary['verified_stop'] and (summary['completed'] or
                         summary['termination_reason'] in ('exploration_exhausted_incomplete', 'time_budget'))
            else:
                passed = summary['completed'] and summary['verified_stop'] and report['inventory_complete']
        else:
            transitions = [json.loads(line) for line in (results/args.run_id/'transitions.jsonl').read_text().splitlines()]
            stops = [json.loads(line) for line in (results/args.run_id/'nav_goals.jsonl').read_text().splitlines()]
            passed = ((logs/'camera_fault.json').exists() and any(t['new_state'] == 'HALT_RECOVER' for t in transitions)
                      and any(s['event'] == 'verified_stop' for s in stops) and summary['verified_stop'])
        report['status'] = 'passed' if passed else 'failed'
    if args.record_slam_inputs or (logs/'mission.log').stat().st_size:
        command = [sys.executable, str(Path(__file__).with_name('slam_run_artifacts.py')), str(logs), str(summary_path)]
        if args.record_slam_inputs:
            command.append('--record')
        completed = subprocess.run(command, capture_output=True, text=True)
        if completed.returncode:
            report['slam_metrics_error'] = completed.stderr
        else:
            report.update(json.loads(completed.stdout))
        if args.record_slam_inputs and any(key in report for key in (
                'slam_metrics_error', 'record_error', 'parameter_error', 'slam_measurement_exit')):
            report['status'] = 'failed'
    (logs/'test_result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k not in ['mission_source_sha256', 'launch_command', 'mission_command']}, indent=2), flush=True)
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
