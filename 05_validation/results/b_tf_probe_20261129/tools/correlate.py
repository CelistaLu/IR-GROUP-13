"""Line up system-clock steps with map->odom receipt gaps and navigation outcomes.

Reads B's probe events (unchanged recorder output), C's nav_goals.jsonl and the
launch log. Writes correlation.json next to this tool's parent folder. Receiver
observations only: no publisher-side causation is claimed by this script itself.
"""
import json
from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parents[1]
run_id = sys.argv[1]
c = root.parents[2]
rows = [json.loads(l) for l in (root / (run_id + '_diagnostic') / 'events.jsonl').read_text().splitlines() if l.strip()]
beats = [r for r in rows if r['kind'] == 'heartbeat']
steps = []
for a, b in zip(beats, beats[1:]):
    wall, mono = (b['wall_ns'] - a['wall_ns']) / 1e9, b['monotonic_s'] - a['monotonic_s']
    if abs(wall - mono) > .1:
        steps.append(dict(monotonic_s=b['monotonic_s'], sim_s=b['sim_s'], step_s=round(wall - mono, 3)))
tf = [r for r in rows if r['kind'] == 'tf' and r['edge'] == 'map->odom']
odom = [r for r in rows if r['kind'] == 'tf' and r['edge'] == 'odom->base_footprint']
scans = [r for r in rows if r['kind'] == 'scan']
gaps = []
for a, b in zip(tf, tf[1:]):
    g = b['monotonic_s'] - a['monotonic_s']
    if g > .2:
        lo, hi = a['monotonic_s'], b['monotonic_s']
        near = [s for s in steps if lo - 1. <= s['monotonic_s'] <= hi + .3]
        gaps.append(dict(start_sim_s=round(a['sim_s'], 3), gap_s=round(g, 3),
                         clock_steps_in_window=near,
                         odom_tf_during=sum(lo < r['monotonic_s'] < hi for r in odom),
                         scans_during=sum(lo < r['monotonic_s'] < hi for r in scans)))
max_odom = max((b['monotonic_s'] - a['monotonic_s'] for a, b in zip(odom, odom[1:])), default=None)
explained = [s for s in steps if any(s in g['clock_steps_in_window'] for g in gaps)]
nav = []
path = c / 'results' / run_id / 'nav_goals.jsonl'
if path.exists():
    for line in path.read_text().splitlines():
        r = json.loads(line)
        if r.get('event') == 'finished':
            nav.append(dict(at=r['at'], kind=r['kind'], status=r.get('status'), error=r.get('error'),
                            cancel_requested=r.get('cancel_requested')))
log = root / run_id / 'launch.log'
extrap = []
if log.exists():
    for line in log.read_text(errors='replace').splitlines():
        m = re.search(r'extrapolation into the future\.\s+Requested time ([\d.]+) but the latest data is at time ([\d.]+)', line)
        if m:
            extrap.append(dict(requested=float(m.group(1)), latest=float(m.group(2)),
                               short_ms=round((float(m.group(1)) - float(m.group(2))) * 1e3, 1),
                               node=line.split(']')[0].lstrip('[')))
result = dict(run_id=run_id, heartbeats=len(beats),
              duration_monotonic_s=round(beats[-1]['monotonic_s'] - beats[0]['monotonic_s'], 2) if beats else None,
              clock_steps=steps, clock_step_intervals_s=[round(b['monotonic_s'] - a['monotonic_s'], 2) for a, b in zip(steps, steps[1:])],
              map_odom_gaps_over_0_2s=gaps, clock_steps_matched_to_a_gap=len(explained),
              gaps_with_a_clock_step=sum(bool(g['clock_steps_in_window']) for g in gaps),
              max_odom_tf_gap_s=round(max_odom, 3) if max_odom else None,
              motion_results=nav, nav_tf_error_102=sum(n['kind'] == 'nav' and n['error'] == 102 for n in nav),
              spin_failures=sum(n['kind'] == 'spin' and n['status'] != 4 and not n['cancel_requested'] for n in nav),
              future_extrapolation_log_lines=extrap)
(root / 'correlation.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps({k: v for k, v in result.items() if k not in ('motion_results', 'future_extrapolation_log_lines')}, indent=1))
print('nav 102:', result['nav_tf_error_102'], 'spin failures:', result['spin_failures'],
      'extrapolation lines:', len(extrap))
