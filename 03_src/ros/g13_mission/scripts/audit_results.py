"""Offline audit of retained live logs and source integrity; no ROS/runtime inputs."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

c_root = Path(__file__).resolve().parents[4]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--legacy-root', type=Path,
                    help='original C checkout containing the November mission logs and results')
args = parser.parse_args()
if args.legacy_root:
    c_root = args.legacy_root.resolve()
validation = c_root/'05_validation/results/mission_node_20261124'
integration = c_root/'06_experiments/mission_integration_20261124'

if not (validation/'before_sha256.json').is_file():
    if args.legacy_root:
        parser.error(f'original source inventory missing from {validation}')
    # The submission contains a compact 36-run archive and a separate validation run.
    # Reuse their audits; neither requires the original machine or a writable checkout.
    sample = c_root/'evidence/verification'
    freeze = c_root/'05_validation/results/c_freeze_20261203_v4/check_c_freeze.py'
    subprocess.run([sys.executable, str(freeze), '--log', str(sample), '--results', str(sample)], check=True)
    with tempfile.TemporaryDirectory() as out:
        subprocess.run([sys.executable, str(c_root/'tools/reproduce.py'), '--out', out], check=True)
    raise SystemExit(0)

def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))

def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]

def integrity(manifest, root, prefix=''):
    original = read(manifest)
    changed = []
    for name, digest in original.items():
        path = root / name.replace('\\', '/').removeprefix(prefix)
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            changed.append(name)
    return {'checked': len(original), 'changed': changed}

report = {'scope': 'offline audit, not another live run',
    'original_c_files': integrity(validation/'before_sha256.json', c_root, 'C_Exploration_Mission/'),
    'teammate_sources': integrity(integration/'teammate_sources_sha256.json', integration),
    'runs': {}}

for path in sorted(validation.glob('c_*/test_result.json')):
    result = read(path)
    run_id = result['run_id']
    output = c_root/'results'/run_id
    row = report['runs'][run_id] = {'harness_status': result['status']}
    if not (output/'summary.json').exists():
        row['summary_missing'] = True
        continue
    summary = read(output/'summary.json')
    row['summary'] = summary
    goals = jsonl(output/'nav_goals.jsonl')
    row['action_results'] = dict(Counter(f"{r['kind']}:status={r['status']}:error={r['error']}"
                                          for r in goals if r['event'] == 'finished'))
    active = set()
    row['overlap_violations'] = []
    for event in goals:
        if event['event'] == 'sent':
            if active:
                row['overlap_violations'].append(event['at'])
            active.add(event['token'])
        elif event['event'] == 'finished':
            active.discard(event['token'])
    row['unfinished_sent_tokens'] = sorted(active)
    poses_path = path.parent/'b_telemetry'/run_id/'poses.csv'
    poses = []
    if poses_path.exists():
        with poses_path.open(newline='') as stream:
            poses = sorted(list(csv.DictReader(stream)), key=lambda p: float(p['stamp']))
    row['stop_checks_against_b_odometry'] = []
    for event in goals:
        if event['event'] not in ('verified_stop', 'final_stop_check') or not event.get('dwell_start'):
            continue
        start, end = event['dwell_start'], event['odom_stamp']
        samples = [p for p in poses if start-1e-7 <= float(p['stamp']) <= end+1e-7]
        check = {'event': event['event'], 'at': event['at'], 'start': start, 'end': end,
                 'samples': len(samples), 'duration_s': end-start}
        if samples:
            check['max_linear_m_s'] = max(abs(float(p['linear'])) for p in samples)
            check['max_angular_rad_s'] = max(abs(float(p['angular'])) for p in samples)
            check['max_sample_gap_s'] = max((float(b['stamp'])-float(a['stamp'])
                for a, b in zip(samples, samples[1:])), default=math.inf)
            check['passed'] = (end-start >= 1. and check['max_linear_m_s'] < .02 and
                check['max_angular_rad_s'] < .05 and check['max_sample_gap_s'] <= .25 and
                event['at']-end <= 1.)
        row['stop_checks_against_b_odometry'].append(check)
    evidence = jsonl(output/'observations.jsonl')
    if evidence:
        positions = [e['observation']['position'] for e in evidence]
        row['evidence'] = {'count': len(evidence),
            'distinct_image_stamps': len({e['observation']['stamp_ns'] for e in evidence}),
            'maximum_spread_m': max(math.dist(a, b) for a in positions for b in positions),
            'all_images_exist': all((path.parent/'images'/e['observation']['image_ref']).is_file() for e in evidence),
            'frames': sorted({e['observation']['frame_id'] for e in evidence})}
    with (output/'targets.csv').open(newline='') as stream:
        row['csv_rows'] = list(csv.DictReader(stream))
    if (output/'final_coverage.json').exists():
        row['coverage'] = read(output/'final_coverage.json')
    metadata_path = path.parent/'b_telemetry'/run_id/'metadata.json'
    if metadata_path.exists():
        metadata = read(metadata_path)
        row['b_recording_status'] = metadata.get('status')
        row['b_metadata'] = metadata
        context = read(output/'run_context.json')
        row['slam_hash_matches_b'] = context['slam_sha256'] == metadata['context']['slam_params_sha256']

final_runs = ['c_branch_b_default_06', 'c_single_exit_mvp_01', 'c_camera_dropout_01']
runtime_files = ['03_src/mission_control/state_machine.py', '03_src/mission_control/strategies.py',
    '03_src/frontiers/frontier_selector.py', '03_src/frontiers/frontier_cleanup.py',
    '03_src/target_register/target_register.py',
    '03_src/ros/g13_mission/g13_mission/node.py', '03_src/ros/g13_mission/g13_mission/support.py',
    '03_src/ros/g13_mission/g13_mission/output.py']
report['final_runtime_sources_match'] = all(
    read(validation/name/'test_context.json')['mission_source_sha256'][source] ==
    hashlib.sha256((c_root/source).read_bytes()).hexdigest()
    for name in final_runs for source in runtime_files)
report['final_audit_passed'] = (not report['teammate_sources']['changed'] and
    report['final_runtime_sources_match'] and all(
        report['runs'][name]['harness_status'] == 'passed' and
        not report['runs'][name]['overlap_violations'] and
        not report['runs'][name]['unfinished_sent_tokens'] and
        report['runs'][name]['slam_hash_matches_b'] and
        all(check['passed'] for check in report['runs'][name]['stop_checks_against_b_odometry'])
        for name in final_runs))

(validation/'audit_results.json').write_text(json.dumps(report, indent=2))
print(json.dumps({k: v for k, v in report.items() if k != 'runs'}, indent=2))
for name, row in report['runs'].items():
    print(name, row.get('action_results'), row.get('stop_checks_against_b_odometry'))
raise SystemExit(0 if report['final_audit_passed'] else 1)
