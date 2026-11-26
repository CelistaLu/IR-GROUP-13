#!/usr/bin/env python3
"""Run one authorized live test in an isolated ROS domain; preserve every attempt.

Truth/fixture placement is test setup only, never sent to C or A/B perception.
This harness never publishes cmd_vel or fabricated perception/odometry.
"""
import argparse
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--test', choices=['exploration', 'mvp', 'fault'], required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--domain', type=int, default=183)
    parser.add_argument('--slam-params-file', type=Path)
    parser.add_argument('--log-root', type=Path, help='Parent directory for per-run test logs')
    parser.add_argument('--wall-limit', type=float, default=1200.)
    args = parser.parse_args()
    c_root = Path(__file__).resolve().parents[4]
    integration = c_root/'06_experiments/mission_integration_20261124'
    workspace = integration/'members/yuxuan_lu/localization'
    sim = integration/'members/sheng_lin/simulation'
    a_sim = integration/'a_live/members/sheng_lin/simulation'
    logs = (args.log_root or c_root/'05_validation/results/mission_node_20261124')/args.run_id
    logs.mkdir(parents=True, exist_ok=False)
    results = c_root/'results'
    if (results/args.run_id).exists():
        raise ValueError('Refusing to overwrite an existing mission run')
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
               GZ_PARTITION='c_mission_'+args.run_id, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1',
               LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='2')
    report = {'test': args.test, 'run_id': args.run_id, 'status': 'failed',
              'domain': args.domain, 'partition': env['GZ_PARTITION'], 'runtime_truth': False}
    if args.test == 'mvp':
        fixture = logs/'single_exit_fixture'
        shutil.copytree(sim, fixture)
        world = fixture/'config/underground_branch_signs.sdf.xacro'
        tree = ET.parse(world)
        world_element = tree.getroot().find('world')
        for model in list(world_element.findall('model')):
            if model.get('name') in ('sign_valve', 'sign_electric'):
                world_element.remove(model)
        world_element.find("model[@name='sign_exit']/pose").text = '-0.8 0.12 0.34 0 0 '+str(math.pi+.45)
        ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
        tree.write(world, encoding='utf-8', xml_declaration=True)
        sim = fixture
        report['fixture'] = {'source': 'B documented live single-board handoff placement',
            'exit_pose': [-.8, .12, .34, 0., 0., math.pi+.45], 'manual_id': 'sign_exit',
            'scope': 'controlled single-EXIT live fixture, not original-map identity or robustness validation'}
    # B committed CRLF shell text. Execute its LF-normalized text with the
    # ORIGINAL $0 so dirname/cwd semantics stay intact; never edit B's file.
    b_launcher = workspace/'scripts/start_with_a.sh'
    launch_text = b_launcher.read_text()
    (logs/'b_launcher_executed.sh').write_text(launch_text)
    launch_cmd = ['bash', '-c', launch_text, str(b_launcher), 'scenario:=branch', 'navigation:=true',
                  'record:=true', 'rviz:=false', 'run_id:='+args.run_id,
                  'output_root:='+str(logs/'b_telemetry'), 'simulation_dir:='+str(sim)]
    mission_cmd = ['ros2', 'run', 'g13_mission', 'mission_node', '--ros-args',
                   '--params-file', str(c_root/'03_src/ros/g13_mission/config/mission.yaml'),
                   '-p', 'run_id:='+args.run_id, '-p', 'output_root:='+str(results), '-p', 'scene:=branch']
    if args.slam_params_file:
        launch_cmd.append('slam_params_file:='+str(args.slam_params_file.resolve()))
        mission_cmd += ['-p', 'slam_params_file:='+str(args.slam_params_file.resolve())]
    if args.test == 'mvp':
        mission_cmd += ['-p', 'required_target_ids:=[sign_exit]']
    if args.test == 'fault':
        mission_cmd += ['-r', '/inspection_camera/image:=/mission_test/camera']
    report['launch_command'], report['mission_command'] = launch_cmd, mission_cmd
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
        launch = start('launch', launch_cmd)
        if args.test == 'fault':
            start('camera_gate', [sys.executable, str(Path(__file__).with_name('camera_fault.py')),
                                 '--output', str(logs/'camera_fault.jsonl')])
        mission = start('mission', mission_cmd)
        if args.test == 'mvp':
            start('detector', [sys.executable, str(a_sim/'vision/sign_detection_node.py'), '--ros-args',
                '-p', 'use_sim_time:=true', '-p', 'target_id:=sign_exit', '-p', 'expected_class:=EXIT',
                '-p', 'evidence_dir:='+str(logs/'images')], a_sim)
        start_wall = time.monotonic()
        parameters_started = False
        fault_stopping = False
        while mission.poll() is None and time.monotonic()-start_wall < args.wall_limit:
            if not parameters_started and time.monotonic()-start_wall > 8:
                parameters_started = True
                start('slam_actual_params', ['ros2', 'param', 'dump', '/slam_toolbox'])
                start('spin_actual_params', ['ros2', 'param', 'dump', '/behavior_server'])
                start('selected_actual_params', [sys.executable,
                    str(Path(__file__).with_name('snapshot_parameters.py')),
                    '--output', str(logs/'selected_actual_params.json')])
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
            time.sleep(.5)  # Harness only, never a ROS callback.
        report['elapsed_wall_s'] = time.monotonic()-start_wall
        report['mission_exit_before_cleanup'] = mission.poll()
        if mission.poll() is None:
            report['harness_timeout_or_launcher_exit'] = True
        stop(mission, 'mission', report)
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
        else:
            transitions = [json.loads(line) for line in (results/args.run_id/'transitions.jsonl').read_text().splitlines()]
            stops = [json.loads(line) for line in (results/args.run_id/'nav_goals.jsonl').read_text().splitlines()]
            passed = ((logs/'camera_fault.json').exists() and any(t['new_state'] == 'HALT_RECOVER' for t in transitions)
                      and any(s['event'] == 'verified_stop' for s in stops) and summary['verified_stop'])
        report['status'] = 'passed' if passed else 'failed'
    (logs/'test_result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k not in ['mission_source_sha256', 'launch_command', 'mission_command']}, indent=2), flush=True)
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
