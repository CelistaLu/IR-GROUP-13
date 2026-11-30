"""Online checks specific to the second review fix (revisit displacement, turn overshoot, wall selection).

Usage: python3 -B fix2_checks.py RUN_ID [RUN_ID ...]   (results under C/results, logs under ./runs)
Writes RUN_ID_fix2.json next to this file. No truth is read.
"""
import csv
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
C = HERE.parents[2]


def jsonl(path):
    return [json.loads(s) for s in path.read_text(encoding='utf-8').splitlines() if s.strip()] if path.exists() else []


def deg(v):
    return None if v is None else round(math.degrees(v), 1)


for run in sys.argv[1:]:
    res, logs = C / 'results' / run, HERE / 'runs' / run
    ops, adapter = jsonl(res / 'nav_goals.jsonl'), jsonl(res / 'adapter.jsonl')
    out = dict(run=run)
    if (res / 'summary.json').exists():
        t0 = json.loads((res / 'summary.json').read_text(encoding='utf-8'))['start_sim_time']
    else:  # Interrupted run: no summary was saved. Use the SYSTEM_READY transition.
        transitions = jsonl(res / 'transitions.jsonl')
        t0 = next(t['at'] for t in transitions if t['event'] == 'SYSTEM_READY')
        out['interrupted'] = dict(summary_saved=False, last_transition_mission_s=round(transitions[-1]['at'] - t0, 1))
        out['wall_counts_from_logs'] = dict(
            issued=len({r['goal']['goal_id'] for r in ops if r['event'] == 'sent' and r['kind'] == 'nav'
                        and r['goal']['data'].get('kind') == 'wall_view'}),
            navigation_finished=sum(r.get('event') == 'wall_navigation_finished' for r in adapter),
            arcs_finished=sum(r.get('event') == 'wall_sweep_finished' for r in adapter),
            rejected=sum(r.get('event') == 'wall_view_rejected' for r in adapter))
        out['registrations'] = [dict(at=round(t['at'] - t0, 1), reason=t['reason']) for t in transitions
                                if t['event'] == 'REGISTRATION_RESULT']
    # Sign confirmation windows: what was moving when each one was triggered.
    last, phases = None, []
    for r in ops:
        if r['event'] == 'sent' and r['kind'] in ('nav', 'spin'):
            last = ('nav to ' if r['kind'] == 'nav' else 'sweep at ') + (r['goal']['data'].get('kind') if r['goal'] else 'start-up')
        if r['event'] == 'confirmation_started':
            phases.append(dict(at=round(r['at'] - t0, 1), cls=r['class_label'], attempt=r['attempt'], mode=r['mode'], during=last))
    out['confirmation_triggers'] = phases

    # 1. Revisit: where the robot actually stopped.
    out['revisits'] = [dict(at=round(r['at'] - t0, 1), event=r['event'], target_id=r.get('target_id'), reason=r.get('reason'),
        planned_displacement_m=r.get('planned_displacement_m'), arrival_displacement_m=r.get('arrival_displacement_m'),
        arrival_sign_range_m=r.get('arrival_sign_range_m'), original_pose_fallback=r.get('original_pose_fallback'),
        displacement_short=r.get('displacement_short'))
        for r in adapter if r.get('event') in ('revisit_arrival', 'revisit_navigation_failed', 'revisit_skipped', 'revisit_pose_rejected')]

    # 3. Sign turns: requested, commanded and the heading error when confirmation began.
    starts = {(r.get('preceding_turn') or {}).get('token'): r for r in ops if r['event'] == 'confirmation_started'}
    turns = []
    for r in ops:
        if r['event'] != 'sign_turn':
            continue
        conf = starts.get(r['token'])
        turns.append(dict(at=round(r['at'] - t0, 1), mode=r['mode'], requested_deg=deg(r['relative_yaw']),
            commanded_deg=deg(r.get('commanded_yaw')), skipped=r.get('reason'),
            error_at_confirm_deg=None if conf is None or conf['alignment_error_deg'] is None else round(conf['alignment_error_deg'], 1)))
    out['sign_turns'] = turns
    out['arc_resets'] = [dict(at=round(r['at'] - t0, 1), requested_deg=deg(r['relative_yaw']), commanded_deg=deg(r.get('commanded_yaw')))
                         for r in ops if r['event'] == 'restore_arc_start']

    # Commanded rotation per Spin from /cmd_vel, integrated up to the next motion.
    rows = []
    samples = logs / 'motion_samples.csv'
    if samples.exists():
        rows = [(float(r['sim_s']), float(r['angular_z_rad_s'])) for r in csv.DictReader(samples.open())]
    sent = [r for r in ops if r['event'] == 'sent']
    finished = {r['token']: r for r in ops if r['event'] == 'finished'}
    spins = []
    for i, s in enumerate(sent):
        if s['kind'] == 'nav' or s.get('target_yaw') is None:
            continue
        end = sent[i + 1]['at'] if i + 1 < len(sent) else s['at'] + 30.
        angle = sum((wa + wb) / 2 * (tb - ta) for (ta, wa), (tb, wb) in zip(rows, rows[1:]) if ta >= s['at'] and tb <= end)
        done = finished.get(s['token'], {})
        spins.append(dict(at=round(s['at'] - t0, 1), kind=s['kind'], command_deg=deg(s['target_yaw']), cmd_vel_deg=deg(angle),
            excess_deg=round(math.degrees(abs(angle) - abs(s['target_yaw'])), 1), status=done.get('status'),
            cancelled=done.get('cancel_requested')))
    out['spin_cmd_vel'] = spins

    # 2. Wall selection cost.
    out['wall_selection'] = [dict(at=round(r['at'] - t0, 1), compute_s=round(r['compute_wall_s'], 2), latency_sim_s=round(r['latency_sim_s'], 2),
        candidates=r['candidates'], still_wanted=r['still_wanted']) for r in adapter if r.get('event') == 'wall_selection']
    out['wall_rejections'] = [dict(at=round(r['at'] - t0, 1), reason=r['reason']) for r in adapter if r.get('event') == 'wall_view_rejected']
    (HERE / (run + '_fix2.json')).write_text(json.dumps(out, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(out, indent=1))
