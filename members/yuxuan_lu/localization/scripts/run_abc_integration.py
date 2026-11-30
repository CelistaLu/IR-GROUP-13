#!/usr/bin/env python3
"""One strict full branch-map integration attempt. Preserve every result."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=90)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=20)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--c-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run-id', default='abc_branch_01')
    args = parser.parse_args()
    c = args.c_root.resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    scripts = Path(__file__).resolve().parent
    run_id = args.run_id
    env = dict(os.environ, ROS_DOMAIN_ID='211', ROS_LOCALHOST_ONLY='1',
               OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1')
    command = [sys.executable, str(c/'03_src/ros/g13_mission/scripts/run_continuous_test.py'),
        '--test', 'search', '--scene', 'branch', '--association-mode', 'class_position',
        '--run-id', run_id, '--domain', '211', '--log-root', str(output), '--wall-limit', '1100']
    manifest = dict(run_id=run_id, a_commit='ea4a210d1a1e2c88aa603d8e402f8e90d78812e9',
        b_runtime_commit='38766d69e7a579fe102b39776d63cd57ca2e5015',
        c_commit='b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b', domain=211,
        command=command, scope='One unseeded branch-map integration pilot; not formal strategy data',
        detector='One continuous RGB node, empty input IDs; no synthetic perception or truth input',
        spin_max_rad_s=.5, slam='B default unchanged', strict_all_three_required=True)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    versions = subprocess.run(['dpkg-query', '-W', '-f=${Package}\t${Version}\n',
        'ros-jazzy-slam-toolbox', 'ros-jazzy-nav2-controller', 'ros-jazzy-rclcpp',
        'ros-jazzy-rmw-fastrtps-cpp'], text=True, capture_output=True)
    (output/'installed_versions.txt').write_text(versions.stdout+versions.stderr)
    probe = harness = None
    with (output/'probe.log').open('x') as plog, (output/'harness.log').open('x') as hlog:
        try:
            probe = subprocess.Popen([sys.executable, str(scripts/'abc_integration_probe.py'),
                '--output', str(output/(run_id+'_diagnostic'))], env=env,
                stdout=plog, stderr=subprocess.STDOUT, start_new_session=True)
            harness = subprocess.Popen(command, env=env, stdout=hlog, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            last_report = time.monotonic()
            while harness.poll() is None:
                if probe.poll() is not None:
                    manifest['probe_ended_early'] = True
                    stop(harness)
                    break
                if time.monotonic()-last_report >= 30:
                    last_report = time.monotonic()
                    progress = output/(run_id+'_diagnostic')/'progress.json'
                    print('ABC progress: '+(progress.read_text() if progress.exists() else 'waiting for probe'), flush=True)
                time.sleep(.5)
            manifest['harness_exit'] = harness.returncode
        finally:
            stop(harness)
            stop(probe)
            manifest['probe_exit'] = probe.returncode if probe else None
    summary = c/'results'/run_id/'summary.json'
    if summary.exists():
        manifest['summary'] = json.loads(summary.read_text())
    manifest['passed'] = (manifest.get('harness_exit') == 0 and manifest['probe_exit'] == 0
                          and manifest.get('summary', {}).get('completed') is True)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print(json.dumps(manifest, indent=2), flush=True)
    return 0 if manifest['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
