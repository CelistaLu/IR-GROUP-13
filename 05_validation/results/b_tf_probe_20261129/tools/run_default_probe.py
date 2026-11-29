#!/usr/bin/env python3
"""One default-SLAM branch exploration on the original WSL host with B's passive probe.

Requested by B in docs/TF_STALL_INVESTIGATION.md (feature/b-tf-stall-diagnostics,
73403e6). B's scripts are used unchanged from ../b_scripts. The C harness, SLAM
file and domain match C's earlier tf_default_diag_01. Not a formal strategy run.
"""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

RUN_ID = 'tf_default_bprobe_01'
DOMAIN = 207
root = Path(__file__).resolve().parents[1]
c = root.parents[2]
b_scripts = root / 'b_scripts'
slam = c / '05_validation/results/tf_comparison_20261126/inputs/slam_b_default.yaml'
b_slam = c / '06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/src/g13_localization/config/slam.yaml'
probe_out = root / (RUN_ID + '_diagnostic')
assert not probe_out.exists() and not (root / RUN_ID).exists() and not (c / 'results' / RUN_ID).exists()
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()


def stop(process):
    # Same stop sequence as B's run_tf_diagnostics.py.
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)


packages = subprocess.run(['dpkg-query', '-W', '-f=${Package}\t${Version}\n', 'ros-jazzy-slam-toolbox',
    'ros-jazzy-nav2-controller', 'ros-jazzy-rclcpp', 'ros-jazzy-rmw-fastrtps-cpp'],
    text=True, capture_output=True)
(root / 'installed_versions.txt').write_text(packages.stdout + packages.stderr)
command = ['bash', str(c / '03_src/ros/g13_mission/scripts/live.sh'), '--test', 'exploration',
           '--run-id', RUN_ID, '--slam-params-file', str(slam), '--log-root', str(root),
           '--domain', str(DOMAIN), '--wall-limit', '650']
manifest = dict(run_id=RUN_ID, condition='default', domain=DOMAIN, command=command,
    host='original WSL host', c_commit='9a4cea561d5b24878c4c3e68c6824eab79157db4',
    b_runtime='workspace copy used by C since 2026-11-24 (B f688e69 sources)',
    b_probe_commit='73403e6', b_scripts_sha256={p.name: sha(p) for p in sorted(b_scripts.glob('*.py'))},
    slam_sha256=sha(slam), slam_identical_to_b_workspace_default=sha(slam) == sha(b_slam),
    install_check=json.loads((root / 'install_check.json').read_text())['mismatched'],
    started_wall=time.strftime('%Y-%m-%d %H:%M:%S %Z'), status='running')
(root / 'manifest.json').write_text(json.dumps(manifest, indent=2))
print('START', RUN_ID, flush=True)
env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_LOCALHOST_ONLY='1',
           OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1')
probe = None
with (root / (RUN_ID + '_probe.log')).open('x') as plog, (root / (RUN_ID + '_harness.log')).open('x') as hlog:
    try:
        probe = subprocess.Popen([sys.executable, str(b_scripts / 'tf_stall_probe.py'), '--output', str(probe_out)],
                                 env=env, stdout=plog, stderr=subprocess.STDOUT, start_new_session=True)
        result = subprocess.run(command, env=env, stdout=hlog, stderr=subprocess.STDOUT)
        manifest['harness_exit'] = result.returncode
    finally:
        stop(probe)
        manifest['probe_exit'] = probe.returncode if probe else None

actual_path = root / RUN_ID / 'selected_actual_params.json'
actual = json.loads(actual_path.read_text()).get('slam_toolbox', {}) if actual_path.exists() else {}
manifest['actual_slam_parameters'] = actual
manifest['parameter_valid'] = actual.get('restamp_tf') is False and actual.get('transform_timeout') == .2
summary_path = c / 'results' / RUN_ID / 'summary.json'
summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
manifest['summary'] = {k: summary.get(k) for k in ('termination_reason', 'completed', 'navigation_goals',
                       'sweeps_failed', 'distance_m', 'start_sim_time', 'end_sim_time')}
with (root / 'analysis.log').open('x') as alog:
    analysis = subprocess.run([sys.executable, str(b_scripts / 'analyze_tf_stalls.py'), str(root)],
                              stdout=alog, stderr=subprocess.STDOUT)
manifest['analysis_exit'] = analysis.returncode
manifest['status'] = 'finished'
manifest['finished_wall'] = time.strftime('%Y-%m-%d %H:%M:%S %Z')
(root / 'manifest.json').write_text(json.dumps(manifest, indent=2))
print('END', json.dumps({k: manifest[k] for k in ('harness_exit', 'probe_exit', 'parameter_valid',
      'analysis_exit', 'summary')}), flush=True)
