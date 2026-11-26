"""Post-run audit: frozen inputs, installed code, action/stop evidence and robot hash provenance."""
import csv
import difflib
import hashlib
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
c = root.parents[2]
integration = c/'06_experiments/mission_integration_20261124'
def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]

before = read(root/'before_sha256.json')
changed = [name for name, digest in before.items() if not (c/name).is_file() or sha(c/name) != digest]
allowed = ['03_src/ros/g13_mission/scripts/run_live_test.py']
checks = {'only_requested_harness_source_change': changed == allowed,
          'work_progress_unchanged': sha(c/'01_planning/work_progress.md') == before['01_planning/work_progress.md']}
installed = read(root/'installed_files.json')['files']
checks['all_36_installed_files_still_match'] = len(installed) == 36 and all(
    sha(Path(r['source'])) == r['source_sha256'] == sha(Path(r['installed'])) for r in installed)
manifest = read(integration/'teammate_sources_sha256.json')
teammate_changes = [name for name, digest in manifest.items() if
    sha(integration.joinpath(*name.replace('\\', '/').split('/'))) != digest]
checks['all_107_teammate_sources_unchanged'] = len(manifest) == 107 and not teammate_changes
provenance = read(root/'provenance.json')
checks['parameter_files_frozen'] = all(sha(Path(info['path'])) == info['sha256'] for info in provenance['slam_files'].values())
checks['default_is_byte_copy_of_b'] = (root/'inputs/slam_b_default.yaml').read_bytes() == Path(provenance['slam_source']).read_bytes()
analysis = read(root/'analysis.json')
rows = analysis['runs']
checks['six_formal_two_diagnostics'] = sum(not r['diagnostic'] for r in rows) == 6 and sum(r['diagnostic'] for r in rows) == 2
checks['all_actual_parameters_valid'] = all(r['valid_parameters'] and r['slam_hash_matches_b'] for r in rows)
checks['both_diagnostic_edges_sampled'] = all(
    set(r.get('tf_receipt_diagnostic', {})) == {'map->odom', 'odom->base_footprint'} and
    all(v['mission_window_ms']['n'] > 0 for v in r['tf_receipt_diagnostic'].values())
    for r in rows if r['diagnostic'])
checks['all_extrapolation_lags_parsed'] = all('lag_ms' in e for r in rows for e in r['tf_events'] if e['type'] in ['future', 'past'])
contexts = []
stop_checks, overlaps = {}, {}
for row in rows:
    name = row['run_id']
    output = c/'results'/name
    context = read(output/'run_context.json')
    params = {k:v for k,v in context['parameters'].items() if k not in ['run_id', 'output_root', 'slam_params_file']}
    contexts.append(params)
    active = set()
    overlap = []
    goals = jsonl(output/'nav_goals.jsonl')
    for event in goals:
        if event['event'] == 'sent':
            if active:
                overlap.append({'at': event['at'], 'active': list(active), 'new': event['token']})
            active.add(event['token'])
        elif event['event'] == 'finished':
            active.discard(event['token'])
    overlaps[name] = {'overlap': overlap, 'unfinished': list(active)}
    with (root/name/'b_telemetry'/name/'poses.csv').open(newline='') as stream:
        poses = sorted(list(csv.DictReader(stream)), key=lambda p:float(p['stamp']))
    checks_for_run = []
    for event in goals:
        if event['event'] not in ['verified_stop', 'final_stop_check'] or event.get('dwell_start') is None:
            continue
        start, end = event['dwell_start'], event['odom_stamp']
        samples = [p for p in poses if start-1e-7 <= float(p['stamp']) <= end+1e-7]
        speed = max((abs(float(p['linear'])) for p in samples), default=999.)
        angular = max((abs(float(p['angular'])) for p in samples), default=999.)
        gap = max((float(b['stamp'])-float(a['stamp']) for a,b in zip(samples,samples[1:])), default=999.)
        passed = end-start >= 1. and speed < .02 and angular < .05 and gap <= .25 and 0 <= event['at']-end <= 1.
        checks_for_run.append({'event': event['event'], 'at': event['at'], 'samples': len(samples),
            'dwell_s': end-start, 'max_linear_m_s': speed, 'max_angular_rad_s': angular, 'max_gap_s': gap, 'passed': passed})
    stop_checks[name] = checks_for_run
checks['mission_parameters_otherwise_identical'] = all(p == contexts[0] for p in contexts)
checks['no_overlapping_or_unfinished_motion'] = all(not v['overlap'] and not v['unfinished'] for v in overlaps.values())
checks['stops_verified_against_b_odometry'] = all(v and all(e['passed'] for e in v) for v in stop_checks.values())
keys = ['world_sha256', 'navigation_params_sha256', 'localization_params_sha256', 'scenarios_sha256']
checks['world_nav_localization_inventory_identical'] = all(len({r['recorder']['metadata']['context'][key] for r in rows}) == 1 for key in keys)

# B hashes generated robot XML including an xacro comment with a unique temporary
# source filename. Reproduce this OFFLINE without editing B or starting any nodes.
from g13_localization.integration import prepare_robot
replay = root/'robot_hash_replay'
replay.mkdir(exist_ok=False)
texts = []
for name in ['first', 'second']:
    folder = replay/name
    folder.mkdir()
    prepare_robot(integration/'members/sheng_lin/simulation/config/tb3_rgb.sdf.xacro', folder/'robot.xacro')
    subprocess.run(['xacro', str(folder/'robot.xacro'), 'namespace:=', '-o', str(folder/'robot.sdf')], check=True)
    texts.append((folder/'robot.sdf').read_text())
diff = ''.join(difflib.unified_diff(texts[0].splitlines(True), texts[1].splitlines(True), fromfile='first/robot.sdf', tofile='second/robot.sdf'))
(replay/'generated_robot.diff').write_text(diff)
stripped = [re.sub(r'<!--.*?-->', '', text, flags=re.S) for text in texts]
checks['robot_xml_directory_difference_only_comments'] = stripped[0] == stripped[1]
replay_evidence = {'raw_sha256': [hashlib.sha256(t.encode()).hexdigest() for t in texts],
    'without_comments_sha256': [hashlib.sha256(t.encode()).hexdigest() for t in stripped],
    'note': 'Offline deterministic replay of identical B robot inputs in two paths; actual per-run raw hashes remain in B metadata.'}
(replay/'result.json').write_text(json.dumps(replay_evidence, indent=2))
report = {'checks': checks, 'all_passed': all(checks.values()), 'changed_existing_files': changed,
          'teammate_changes': teammate_changes, 'stop_checks': stop_checks, 'motion_checks': overlaps,
          'robot_replay': replay_evidence}
(root/'final_integrity.json').write_text(json.dumps(report, indent=2))
print(json.dumps(checks, indent=2))
raise SystemExit(0 if report['all_passed'] else 1)
