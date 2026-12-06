"""Offline, read-only run analysis. Writes only this experiment's analysis files."""
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import statistics

root = Path(__file__).resolve().parents[1]
c = root.parents[2]

def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))

def lines(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]

def distribution(values):
    if not values:
        return {'n': 0}
    ordered = sorted(values)
    return {'n': len(values), 'mean': statistics.mean(values), 'median': statistics.median(values),
            'min': min(values), 'max': max(values), 'p95': ordered[math.ceil(.95*len(ordered))-1]}

def parse_launch(path):
    tf_events, other_errors, filter_events = [], [], []
    shutdown = False
    for number, raw in enumerate(path.read_text(encoding='utf-8', errors='replace').splitlines(), 1):
        raw = re.sub(r'\x1b\[[0-9;]*m', '', raw)
        if 'user interrupted with ctrl-c' in raw.lower() or 'signal_handler(sigint' in raw.lower():
            shutdown = True
        process = re.match(r'^\[([^\]]+)-\d+\]', raw)
        if not process:
            process = re.match(r'^\[(?:ERROR|WARN|INFO|FATAL)\]\s*\[([^\]]+)-\d+\]', raw)
        node = process.group(1) if process else 'launch_or_unlabelled'
        severity = re.search(r'\[(ERROR|WARN|INFO|FATAL)\]', raw)
        severity = severity.group(1) if severity else None
        message = re.sub(r'^.*?\[(?:ERROR|WARN|INFO|FATAL)\]\s*\[[^]]+\]\s*\[[^]]+\]:?\s*', '', raw)
        event = {'line': number, 'node': node, 'severity': severity, 'message': message,
                 'during_shutdown': shutdown}
        lower = message.lower()
        if 'process has died' in lower:
            code = re.search(r'exit code (-?\d+)', message)
            event['normalized'] = f"process exit {code.group(1) if code else 'unknown'} (shutdown={shutdown})"
            other_errors.append(event)
            continue  # /tf remappings in a command line are NOT TF query errors.
        if 'message filter dropping message' in lower:
            event['type'] = ('filter_queue_full' if 'queue is full' in lower else
                'filter_before_cache' if 'earlier than all the data' in lower else 'filter_other')
            filter_events.append(event)
            continue
        direction = ('future' if 'extrapolation into the future' in lower else
                     'past' if 'extrapolation into the past' in lower else None)
        is_tf = direction is not None or 'tf error:' in lower or (severity in ('WARN', 'ERROR', 'FATAL') and
            (re.search(r'\btf\b|tf_error|transform|extrapolat', lower) is not None))
        if is_tf:
            event['type'] = direction or ('data_too_old' if 'transform data too old' in lower else
                'age_detail' if 'data time:' in lower and 'transform time:' in lower else
                'frame_missing' if 'does not exist' in lower or 'invalid frame' in lower else
                'transform_timeout' if 'timed out' in lower or 'timeout' in lower else
                'goal_transform_failed' if 'unable to transform goal pose' in lower else
                'source_invalid_stop' if 'robot to stop due to invalid source' in lower else 'other_tf')
            match = re.search(r'Requested time\s+([0-9.]+).*?(latest|earliest) data is at time\s+([0-9.]+)', message)
            if match:
                requested, available = float(match.group(1)), float(match.group(3))
                event.update(requested_sim_s=requested, available_sim_s=available,
                    lag_ms=round(abs(requested-available)*1000., 6),
                    signed_request_minus_available_ms=round((requested-available)*1000., 6))
            age = re.search(r'Data time:\s*(\d+)s\s*(\d+)ns, Transform time:\s*(\d+)s\s*(\d+)ns', message)
            if age:
                ds, dns, ts, tns = map(int, age.groups())
                requested, available = ds+dns/1e9, ts+tns/1e9
                event.update(requested_sim_s=requested, available_sim_s=available,
                    lag_ms=round((requested-available)*1000., 6),
                    signed_request_minus_available_ms=round((requested-available)*1000., 6))
            frames = re.search(r'from frame \[([^]]+)\] to frame \[([^]]+)\]', message)
            if frames:
                event['lookup_frames'] = list(frames.groups())
            tf_events.append(event)
        elif severity in ('ERROR', 'FATAL') or (severity == 'WARN' and
            any(word in lower for word in ['collision ahead', 'spin failed', 'aborting handle'])):
            event['normalized'] = re.sub(r'[-+]?\b\d+(?:\.\d+)?\b', '<n>', message)
            event['normalized'] = re.sub(r'/tmp/g13_b_[^/\s]+', '/tmp/g13_b_<run>', event['normalized'])
            other_errors.append(event)
    return tf_events, other_errors, filter_events

def analyze(check_path):
    check = read(check_path)
    log = check_path.parent
    name = log.name
    output = c/'results'/name
    summary = read(output/'summary.json') if (output/'summary.json').exists() else {}
    row = {'run_id': name, 'condition': check['condition'], 'diagnostic': check['diagnostic'],
           'valid_parameters': check['parameter_valid'], 'needs_review': check['needs_review'],
           'actual_parameters': check['actual_parameters'], 'summary': summary}
    for key in ['termination_reason', 'verified_stop', 'elapsed_sim_s', 'distance_m', 'recoveries']:
        row[key] = summary.get(key)
    goals = lines(output/'nav_goals.jsonl') if (output/'nav_goals.jsonl').exists() else []
    nav = [r for r in goals if r.get('kind') == 'nav']
    finished = [r for r in nav if r['event'] == 'finished']
    row['goals_sent'] = sum(r['event'] == 'sent' for r in nav)
    row['goals_succeeded'] = sum(r['status'] == 4 and r['error'] == 0 for r in finished)
    row['goals_aborted'] = sum(r['status'] == 6 for r in finished)
    row['aborted_by_error'] = dict(Counter(str(r['error']) for r in finished if r['status'] == 6))
    row['goals_tf102'] = row['aborted_by_error'].get('102', 0)
    row['goals_cancelled'] = sum(r['status'] == 5 and r['cancel_requested'] for r in finished)
    row['cancel_requests'] = len({r['token'] for r in nav if r['event'] == 'cancel_requested'})
    row['other_nav_results'] = [r for r in finished if r['status'] not in (4, 5, 6) or
        (r['status'] == 5 and not r['cancel_requested']) or (r['status'] == 4 and r['error'] != 0)]
    row['unfinished_nav'] = row['goals_sent']-len(finished)
    row['spin_results'] = dict(Counter(f"status={r['status']},error={r['error']},cancel_requested={r['cancel_requested']}"
        for r in goals if r.get('kind') == 'spin' and r['event'] == 'finished'))
    tf_events, other, filters = parse_launch(log/'launch.log')
    row['tf_events'], row['other_error_events'], row['tf_filter_events'] = tf_events, other, filters
    row['tf_counts_by_node_type'] = dict(Counter(f"{e['node']}:{e['type']}" for e in tf_events))
    row['tf_future'] = sum(e['type'] == 'future' for e in tf_events)
    row['tf_past'] = sum(e['type'] == 'past' for e in tf_events)
    row['tf_data_too_old'] = sum(e['type'] == 'data_too_old' for e in tf_events)
    row['other_errors_grouped'] = dict(Counter(f"{e['node']}: {e['normalized']}" for e in other))
    row['filter_counts'] = dict(Counter(f"{e['node']}:{e['type']}" for e in filters))
    coverage = output/'final_coverage.json'
    if coverage.exists():
        row['coverage'] = read(coverage)
        row['interior_known_pct'] = row['coverage']['interior_known_fraction']*100
        row['reachable_known_pct'] = row['coverage']['reachable_center_known_fraction']*100
    recorder = log/'b_telemetry'/name
    pose_path = recorder/'poses.csv'
    poses = []
    malformed = []
    if pose_path.exists():
        with pose_path.open(newline='') as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            for number, p in enumerate(reader, 2):
                try:
                    for key in ['stamp', 'odom_x', 'odom_y', 'odom_qz', 'odom_qw', 'linear', 'angular']:
                        assert math.isfinite(float(p[key]))
                    if p['map_valid'] == 'True':
                        for key in ['map_x', 'map_y', 'map_qz', 'map_qw']:
                            assert math.isfinite(float(p[key]))
                    assert p['map_valid'] in ['True', 'False']
                    poses.append(p)
                except Exception as error:
                    malformed.append({'line': number, 'error': str(error)})
    mission_poses = [p for p in poses if summary.get('start_sim_time') is not None and
        summary['start_sim_time'] <= float(p['stamp']) <= summary['end_sim_time']]
    def pose_stats(ps):
        valid = sum(p['map_valid'] == 'True' for p in ps)
        return {'rows': len(ps), 'map_valid': valid, 'map_invalid': len(ps)-valid,
                'map_valid_pct': 100*valid/len(ps) if ps else None,
                'invalid_reasons': dict(Counter(p['invalid_reason'] for p in ps if p['map_valid'] != 'True'))}
    metadata_path = recorder/'metadata.json'
    metadata = read(metadata_path) if metadata_path.exists() else {}
    row['recorder'] = {'file_exists': pose_path.exists(), 'all': pose_stats(poses),
        'mission_window': pose_stats(mission_poses), 'malformed_rows': malformed,
        'before_mission': pose_stats([p for p in poses if summary.get('start_sim_time') is not None and
                                      float(p['stamp']) < summary['start_sim_time']]),
        'after_mission': pose_stats([p for p in poses if summary.get('end_sim_time') is not None and
                                     float(p['stamp']) > summary['end_sim_time']]),
        'status': metadata.get('status'), 'metadata': metadata,
        'tf_log_events': [e for e in tf_events if e['node'] == 'trace_recorder'],
        'note': 'trace_recorder catches TransformException silently; inspect map_valid and invalid_reason, not logs alone.'}
    row['poses_rows'] = len(poses)
    row['poses_invalid'] = row['recorder']['all']['map_invalid']
    row['mission_pose_invalid_pct'] = (100-row['recorder']['mission_window']['map_valid_pct']) if mission_poses else None
    if (output/'run_context.json').exists():
        context = read(output/'run_context.json')
        row['slam_hash_matches_b'] = context['slam_sha256'] == metadata.get('context', {}).get('slam_params_sha256')
    if (output/'events.jsonl').exists():
        row['health_faults'] = [e for e in lines(output/'events.jsonl') if e.get('kind') in ['SENSOR_STALE', 'FATAL']]
    if (output/'transitions.jsonl').exists():
        row['recovery_entries'] = [e for e in lines(output/'transitions.jsonl') if
            (e['new_state'] == 'HALT_RECOVER' and e['old_state'] != 'HALT_RECOVER') or e['reason'] == 'recovery_limit']
    probe = root/(name+'_tf_receipts.jsonl')
    if probe.exists():
        samples = lines(probe)
        row['tf_receipt_diagnostic'] = {}
        for edge in ['map->odom', 'odom->base_footprint']:
            all_edge = [r for r in samples if r['edge'] == edge]
            mission = [r for r in all_edge if summary['start_sim_time'] <= r['received_sim_s'] <= summary['end_sim_time']]
            values = [round(r['signed_age_ms'], 6) for r in mission]  # Nanosecond precision; remove float subtraction noise.
            stats = distribution(values)
            stats['positive_age_count'] = sum(v > 0 for v in values)
            stats['future_dated_count'] = sum(v < 0 for v in values)
            stats['over_20ms_count'] = sum(v > 20 for v in values)
            row['tf_receipt_diagnostic'][edge] = {'mission_window_ms': stats,
                'whole_launch_ms': distribution([r['signed_age_ms'] for r in all_edge]),
                'sim_receipt_gap_ms': distribution([(b['received_sim_s']-a['received_sim_s'])*1000.
                    for a,b in zip(mission, mission[1:])]),
                'wall_receipt_gap_ms': distribution([(b['received_monotonic_s']-a['received_monotonic_s'])*1000.
                    for a,b in zip(mission, mission[1:])]),
                'largest_receipt_gaps': sorted([{'previous_receive_sim_s': a['received_sim_s'],
                    'next_receive_sim_s': b['received_sim_s'], 'previous_stamp_sim_s': a['stamp_sim_s'],
                    'next_stamp_sim_s': b['stamp_sim_s'],
                    'sim_gap_ms': (b['received_sim_s']-a['received_sim_s'])*1000.,
                    'wall_gap_ms': (b['received_monotonic_s']-a['received_monotonic_s'])*1000.,
                    'next_receive_minus_previous_stamp_ms': (b['received_sim_s']-a['stamp_sim_s'])*1000.}
                    for a,b in zip(mission, mission[1:])], key=lambda r:-r['sim_gap_ms'])[:5]}
    return row

rows = [analyze(p) for p in sorted(root.glob('tf_*/experiment_check.json'))]
order = [r['run_id'] for r in lines(root/'run_order.jsonl')]
rows.sort(key=lambda r: order.index(r['run_id']))
grouped = {}
metrics = ['elapsed_sim_s', 'distance_m', 'goals_sent', 'goals_succeeded', 'goals_aborted', 'goals_tf102',
           'goals_cancelled', 'tf_future', 'tf_past', 'interior_known_pct', 'reachable_known_pct',
           'poses_rows', 'poses_invalid', 'mission_pose_invalid_pct', 'recoveries', 'tf_data_too_old']
for condition in ['default', 'restamp']:
    group = [r for r in rows if r['condition'] == condition and not r['diagnostic'] and not r['needs_review']]
    grouped[condition] = {'n': len(group), 'metrics': {m: distribution([r[m] for r in group if r.get(m) is not None])
        for m in metrics}, 'pooled': {m: sum(r.get(m, 0) for r in group)
        for m in ['goals_sent', 'goals_succeeded', 'goals_aborted', 'goals_tf102', 'goals_cancelled', 'tf_future', 'tf_past']}}
report = {'runs': rows, 'formal_summary': grouped,
          'localization_error': 'Not measured: there is no independent ground-truth trajectory, and comparing wheel odometry against itself cannot replace localization error.'}
(root/'analysis.json').write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
with (root/'run_metrics.csv').open('w', newline='', encoding='utf-8') as stream:
    writer = csv.DictWriter(stream, fieldnames=['run_id', 'condition', 'diagnostic', 'needs_review',
        'termination_reason', 'verified_stop']+metrics)
    writer.writeheader()
    for row in rows:
        writer.writerow({k: row.get(k) for k in writer.fieldnames})
print(json.dumps({'runs': len(rows), 'formal_summary': grouped}, indent=2))
