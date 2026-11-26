#!/usr/bin/env python3
"""Run unchanged B+C on branch map; preserve failures and passive diagnostics."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--c-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    c = args.c_root.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    output = args.output.resolve()
    manifest = {'b_runtime_commit': 'f688e69248e4e1028f13c06395b59ae8b329467d',
                'c_commit': '9a4cea561d5b24878c4c3e68c6824eab79157db4',
                'scope': 'cloud diagnostic reproduction; not original WSL host or formal strategy comparison',
                'runs': []}
    packages = subprocess.run(['dpkg-query', '-W', '-f=${Package}\t${Version}\n',
        'ros-jazzy-slam-toolbox', 'ros-jazzy-nav2-controller', 'ros-jazzy-rclcpp',
        'ros-jazzy-rmw-fastrtps-cpp'], text=True, capture_output=True)
    (output / 'installed_versions.txt').write_text(packages.stdout + packages.stderr)
    default = c / '06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/src/g13_localization/config/slam.yaml'
    for index, condition in enumerate(('default', 'restamp')):
        run_id = 'b_tf_' + condition + '_01'
        domain = 191 + index
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
                   OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1')
        slam = default
        if condition == 'restamp':
            import yaml
            params = yaml.safe_load(default.read_text())
            params['slam_toolbox']['ros__parameters'].update(restamp_tf=True, transform_timeout=2.0)
            slam = output / 'slam_restamp.yaml'
            slam.write_text(yaml.safe_dump(params, sort_keys=False))
        command = [sys.executable, str(c / '03_src/ros/g13_mission/scripts/run_live_test.py'),
            '--test', 'exploration', '--run-id', run_id, '--domain', str(domain),
            '--slam-params-file', str(slam), '--log-root', str(output), '--wall-limit', '650']
        item = dict(run_id=run_id, condition=condition, domain=domain, command=command,
                    slam_sha256=hashlib.sha256(slam.read_bytes()).hexdigest())
        (output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        probe = None
        with (output / (run_id + '_probe.log')).open('x') as plog, (output / (run_id + '_harness.log')).open('x') as hlog:
            try:
                probe = subprocess.Popen([sys.executable, str(root / 'scripts/tf_stall_probe.py'),
                    '--output', str(output / (run_id + '_diagnostic'))], env=env,
                    stdout=plog, stderr=subprocess.STDOUT, start_new_session=True)
                result = subprocess.run(command, env=env, stdout=hlog, stderr=subprocess.STDOUT)
                item['harness_exit'] = result.returncode
            finally:
                stop(probe)
                item['probe_exit'] = probe.returncode if probe else None
        manifest['runs'].append(item)
        (output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        print(json.dumps(item), flush=True)
    # Test harness outcome is preserved separately; a mission failure is valuable evidence.
    return 0 if all(item['probe_exit'] == 0 for item in manifest['runs']) else 1


if __name__ == '__main__':
    raise SystemExit(main())
