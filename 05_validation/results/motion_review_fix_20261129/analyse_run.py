"""Post-run checks for one motion-validation run. Truth is used only here, offline.

Usage: python3 -B analyse_run.py RUN_ID   (run logs under ./runs/RUN_ID)
Writes RUN_ID_analysis.json next to this file and prints a short report.
"""
from collections import Counter
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
C = HERE.parents[2]
UPDATE = HERE.parent / 'motion_update_20261129'


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


audit = load('audit_motion', UPDATE / 'audit_motion.py')
offline = load('offline_estimate', UPDATE / 'offline_estimate.py')


def jsonl(path):
    return [json.loads(s) for s in path.read_text(encoding='utf-8').splitlines() if s.strip()] if path.exists() else []


run = sys.argv[1]
result, logs = C / 'results' / run, HERE / 'runs' / run
base = audit.evaluate(result, logs)
summary = base['summary']
ops, adapter = jsonl(result / 'nav_goals.jsonl'), jsonl(result / 'adapter.jsonl')
telemetry, transitions = jsonl(result / 'telemetry.jsonl'), jsonl(result / 'transitions.jsonl')
sent = {r['token']: r for r in ops if r['event'] == 'sent'}
finished = {r['token']: r for r in ops if r['event'] == 'finished'}
out = dict(run=run)

out['summary'] = {k: summary.get(k) for k in (
    'termination_reason', 'completed', 'verified_stop', 'elapsed_sim_s', 'distance_m', 'registered_ids',
    'missing_ids', 'recoveries', 'sweeps_failed', 'navigation_goals', 'confirmation_attempts',
    'wall_view_enabled', 'wall_view_counts', 'wall_view_rejection_reasons', 'wall_total_m', 'wall_seen_m',
    'wall_abandoned_m', 'wall_remaining_m', 'wall_viewpoint_attempts')}
harness = logs / 'test_result.json'
out['harness'] = json.loads(harness.read_text()) if harness.exists() else None

# a. start-up sweep
out['startup_was_first_motion'] = base['startup_was_first']
out['startup_sweeps'] = [dict(token=s['token'], status=s.get('status'), cancelled=s.get('cancelled'),
    wheel_deg=None if s.get('wheel_angle_rad') is None else round(math.degrees(s['wheel_angle_rad']), 1),
    seconds=round(s['stop'] - s['start'], 1) if 'stop' in s else None) for s in base['startup_sweeps']]
out['full_startup_sweeps'] = base['full_startup_sweeps']

# b. spin speed: commanded and wheel odometry during rotation actions
spins = [m for m in base['motion_intervals'] if m.get('cmd_max_abs') is not None]
out['rotation_actions'] = dict(Counter(m['kind'] for m in base['motion_intervals'] if 'kind' in m))
out['max_commanded_rad_s'] = max((m['cmd_max_abs'] for m in spins), default=None)
out['max_wheel_rad_s'] = max((m['odom_max_abs'] for m in base['motion_intervals'] if m.get('odom_max_abs') is not None), default=None)
out['sweep_timeouts'] = len(base['sweep_timeouts'])
out['spin_server_timeouts_702'] = len(base['spin_server_timeouts'])
out['spin_failures_not_cancelled'] = [dict(kind=r['kind'], token=r['token'], status=r['status'], error=r['error'])
    for r in finished.values() if r['kind'] != 'nav' and not r['cancel_requested'] and (r['status'] != 4 or r['error'] != 0)]

# c/d. aiming, retries, revisits, attempts per physical sign
turns = [r for r in ops if r['event'] == 'sign_turn']
out['sign_turns'] = [dict(mode=r['mode'], cls=r['target_id'], deg=None if r['relative_yaw'] is None else round(math.degrees(r['relative_yaw']), 1),
                          reason=r.get('reason')) for r in turns]
out['confirmations'] = [dict(cls=r['class_label'], mode=r['mode'], attempt=r['attempt'],
    error_deg=None if r['alignment_error_deg'] is None else round(r['alignment_error_deg'], 1),
    turn=(r.get('preceding_turn') or {}).get('outcome'), at=round(r['at'], 1)) for r in base['confirmations']]
out['alignment_error_after_successful_align_deg'] = [round(v, 1) for v in base['alignment_degrees']]
out['retry_turn_deg'] = [round(math.degrees(r['relative_yaw']), 1) for r in turns
                         if r['mode'] == 'retry' and r['relative_yaw'] is not None and not r.get('reason')]
out['max_attempt_number'] = max((r['attempt'] for r in base['confirmations'] if r['attempt']), default=0)
out['confirm_outcomes'] = [dict(at=round(t['at'], 1), reason=t['reason']) for t in transitions
                           if t['reason'] in ('confirmation_succeeded', 'confirmation_failed', 'confirmation_failed_try_offset')]
out['trigger_rejections'] = dict(Counter(r['reason'] for r in adapter if r.get('event') == 'trigger_rejected'))
out['revisit_events'] = dict(Counter(r['event'] for r in base['active_revisits']))

# first-arrival heading restore for wall viewpoints
restores = [r for r in ops if r['event'] == 'restore_arc_start']
wall_arrivals = [r for r in finished.values() if r['kind'] == 'nav' and not r['cancel_requested']
                 and r['status'] == 4 and r['goal']['data'].get('kind') == 'wall_view']
arc_resets = [r for r in finished.values() if r['kind'] == 'arc_reset']
errors = sorted(abs(math.degrees(r['relative_yaw'])) for r in restores)
out['wall_heading_restore'] = dict(arrivals=len(wall_arrivals), restore_checks=len(restores),
    turns_issued=len(arc_resets), turns_ok=sum(r['status'] == 4 and r['error'] == 0 for r in arc_resets),
    arrival_error_deg_median=round(errors[len(errors) // 2], 1) if errors else None,
    arrival_error_deg_max=round(errors[-1], 1) if errors else None)

# Heading when each wall arc actually STARTS, from B's map poses (fix 3 check).
poses = audit.read_csv(logs / 'b_telemetry' / run / 'poses.csv')
stamps = [float(p['stamp']) for p in poses]
starts = []
for r in ops:
    if r['event'] == 'sent' and r['kind'] == 'spin' and r['goal'] and r['goal']['data'].get('kind') == 'wall_view':
        i = min(range(len(stamps)), key=lambda k: abs(stamps[k] - r['at']))
        if poses[i]['map_valid'] == 'True':
            yaw = 2 * math.atan2(float(poses[i]['map_qz']), float(poses[i]['map_qw']))
            delta = yaw - r['goal']['data']['yaw']
            starts.append(abs(math.degrees(math.atan2(math.sin(delta), math.cos(delta)))))
ordered = sorted(starts)
out['wall_arc_start_heading_error_deg'] = dict(arcs=len(starts),
    median=round(ordered[len(ordered) // 2], 1) if ordered else None,
    max=round(ordered[-1], 1) if ordered else None, all=[round(v, 1) for v in starts])

# selection cost of the wall phase
sel = [r for r in adapter if r.get('event') == 'wall_selection']
if sel:
    comp, lat = sorted(r['compute_wall_s'] for r in sel), sorted(r['latency_wall_s'] for r in sel)
    out['wall_selection'] = dict(calls=len(sel), compute_s_median=round(comp[len(comp) // 2], 2), compute_s_max=round(comp[-1], 2),
        latency_s_median=round(lat[len(lat) // 2], 2), latency_s_max=round(lat[-1], 2),
        latency_sim_s_max=round(max(r['latency_sim_s'] for r in sel), 2),
        arrived_too_late=sum(not r['still_wanted'] for r in sel), empty=sum(r['candidates'] == 0 for r in sel))

# e/f. termination and TF-type navigation aborts
nav_end = [r for r in finished.values() if r['kind'] == 'nav']
out['navigation'] = dict(total=len(nav_end), succeeded=sum(r['status'] == 4 and r['error'] == 0 for r in nav_end),
    cancelled=sum(bool(r['cancel_requested']) for r in nav_end),
    errors=dict(Counter(str(r['error']) for r in nav_end if not r['cancel_requested'] and (r['status'] != 4 or r['error'] != 0))))
out['nav_102'] = len(base['nav_102'])
out['health_events'] = dict(Counter(h for r in telemetry for h in r.get('health', [])))
launch = logs / 'launch.log'
out['extrapolation_log_lines'] = launch.read_text(errors='replace').count('extrapolation into the future') if launch.exists() else None
watch = HERE / 'runs' / (run + '_clock_steps.txt')
out['clock_steps'] = [s for s in watch.read_text().splitlines() if 'stepped' in s] if watch.exists() else None

# h. which TRUE signs had a geometrically qualifying view, at the poses of real online camera frames
if (result / 'final_map.npy').exists():
    grid = np.load(result / 'final_map.npy')
    meta = json.loads((result / 'final_map.json').read_text())
    q = meta['orientation']
    origin = (*meta['origin'], 2 * math.atan2(q[2], q[3]))
    truth = offline.signs(summary['scene'])
    frames = [r for r in telemetry if r.get('event') == 'camera_view_pose']
    settings = offline.WallSettings()
    first = {}
    for f in frames:
        for key, (xy, normal) in truth.items():
            if key not in first and offline.point_visible(grid, meta['resolution'], origin, tuple(f['robot_pose']), xy, normal, settings):
                first[key] = round(f['image_stamp'] - summary['start_sim_time'], 1)
    out['camera_frames_used'] = len(frames)
    out['signs_with_good_view'] = dict(count=len(first), of=len(truth), first_seen_mission_s=first)
    # registered targets against truth (nearest same-class true board centre in the map frame)
    registered = json.loads((result / 'targets.json').read_text()) if (result / 'targets.json').exists() else []
    rows = registered if isinstance(registered, list) else registered.get('targets', registered.get('records', []))
    checks = []
    for item in rows:
        cls = str(item.get('class_label', '')).upper()
        pool = [(math.hypot(item['x'] - xy[0], item['y'] - xy[1]), key) for key, (xy, _) in truth.items() if cls.lower() in key.lower()]
        if pool:
            d, key = min(pool)
            checks.append(dict(id=item.get('target_id'), nearest_truth=key, horizontal_error_m=round(d, 3)))
    out['registered_vs_truth'] = checks

(HERE / (run + '_analysis.json')).write_text(json.dumps(out, indent=2) + '\n')
print(json.dumps(out, indent=1))
