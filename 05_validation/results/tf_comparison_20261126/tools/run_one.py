"""Experiment wrapper; unchanged live harness owns simulation and C lifecycle."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument('--condition', choices=['default', 'restamp'], required=True)
parser.add_argument('--run-id', required=True)
parser.add_argument('--domain', type=int, required=True)
parser.add_argument('--diagnostic', action='store_true')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
c = root.parents[2]
assert (root/'preflight_passed.json').is_file()
scripts = c/'03_src/ros/g13_mission/scripts'
slam = root/'inputs'/('slam_b_default.yaml' if args.condition == 'default' else 'slam_restamp.yaml')
assert not (root/args.run_id).exists() and not (c/'results'/args.run_id).exists()
command = ['bash', str(scripts/'live.sh'), '--test', 'exploration', '--run-id', args.run_id,
           '--slam-params-file', str(slam), '--log-root', str(root), '--domain', str(args.domain)]
context = {'run_id': args.run_id, 'condition': args.condition, 'diagnostic': args.diagnostic,
           'domain': args.domain, 'command': command, 'status': 'running'}
(root/'current_run.json').write_text(json.dumps(context, indent=2))
with (root/'run_order.jsonl').open('a') as stream:
    stream.write(json.dumps(context)+'\n')
print('START', args.run_id, 'condition='+args.condition, 'diagnostic='+str(args.diagnostic), flush=True)
probe = None
probe_log = None
if args.diagnostic:
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
               OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1')
    probe_log = (root/(args.run_id+'_probe.log')).open('x')
    probe = subprocess.Popen([sys.executable, str(Path(__file__).with_name('tf_receipt_probe.py')),
        '--output', str(root/(args.run_id+'_tf_receipts.jsonl'))], env=env,
        stdout=probe_log, stderr=subprocess.STDOUT, start_new_session=True)
try:
    with (root/(args.run_id+'_harness.log')).open('x') as stream:
        result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
    context['harness_exit_code'] = result.returncode
finally:
    if probe is not None:
        if probe.poll() is None:
            os.killpg(probe.pid, signal.SIGINT)
            probe.wait(timeout=20.)
        context['probe_exit_code'] = probe.returncode
        probe_log.close()

log = root/args.run_id
actual_path = log/'selected_actual_params.json'
actual = json.loads(actual_path.read_text()).get('slam_toolbox', {}) if actual_path.exists() else {}
expected = {'restamp_tf': args.condition == 'restamp',
            'transform_timeout': .2 if args.condition == 'default' else 2.}
context['expected_parameters'] = expected
context['actual_parameters'] = actual
context['parameter_valid'] = all(actual.get(k) == v for k, v in expected.items())
summary_path = c/'results'/args.run_id/'summary.json'
summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
context['summary'] = summary
context['needs_review'] = (not context['parameter_valid'] or not summary or
    summary.get('start_sim_time') is None or summary.get('navigation_goals', 0) == 0)
result_path = log/'test_result.json'
if result_path.exists():
    harness = json.loads(result_path.read_text())
    context['harness_timeout_or_launcher_exit'] = harness.get('harness_timeout_or_launcher_exit', False)
    context['needs_review'] |= context['harness_timeout_or_launcher_exit']
if summary_path.exists() and (summary_path.parent/'final_map.npy').exists():
    scene = c/'06_experiments/mission_integration_20261124/members/sheng_lin/simulation/config/underground_branch_signs.sdf.xacro'
    with (log/'coverage_evaluation.log').open('x') as stream:
        evaluation = subprocess.run([sys.executable, str(c/'03_src/frontiers/evaluate_coverage.py'),
            str(summary_path.parent), str(scene)], stdout=stream, stderr=subprocess.STDOUT)
    context['coverage_exit_code'] = evaluation.returncode
context['status'] = 'needs_review' if context['needs_review'] else 'finished'
(log/'experiment_check.json').write_text(json.dumps(context, indent=2))
(root/'current_run.json').write_text(json.dumps(context, indent=2))
print('END', args.run_id, context['status'], 'params='+str(context['parameter_valid']),
      'reason='+str(summary.get('termination_reason')), 'goals='+str(summary.get('navigation_goals')),
      'distance='+str(summary.get('distance_m')), flush=True)
raise SystemExit(2 if context['needs_review'] else 0)
