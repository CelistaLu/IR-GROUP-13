"""Which activity was running when each confirmation was triggered; wall viewpoint gains and time use."""
import json, sys
from pathlib import Path
C = Path(__file__).resolve().parents[3]
for run in sys.argv[1:]:
    res = C / 'results' / run
    ops = [json.loads(s) for s in (res / 'nav_goals.jsonl').read_text(encoding='utf-8').splitlines() if s]
    adapter = [json.loads(s) for s in (res / 'adapter.jsonl').read_text(encoding='utf-8').splitlines() if s]
    summary = json.loads((res / 'summary.json').read_text(encoding='utf-8'))
    t0 = summary['start_sim_time']
    kind = lambda g: 'start-up sweep' if g is None else g['data'].get('kind')
    print('=====', run)
    last = None
    for r in ops:
        if r['event'] == 'sent' and r['kind'] in ('nav', 'spin'):
            last = ('nav to ' if r['kind'] == 'nav' else 'sweep at ') + str(kind(r['goal'])) if r['goal'] else 'start-up sweep'
        if r['event'] == 'confirmation_started':
            print('  %6.1f s  %-8s attempt %s (%s)  triggered during: %s' % (r['at'] - t0, r['class_label'], r['attempt'], r['mode'], last))
    wall = {}
    for r in ops:
        if r['event'] == 'sent' and r['kind'] == 'nav' and r['goal']['data'].get('kind') == 'wall_view':
            wall.setdefault(r['goal']['goal_id'], (r['at'] - t0, r['goal']['data']['expected_wall_length_m']))
    if wall:
        gains = [g for _, g in wall.values()]
        print('  wall viewpoints sent %d, first at %.1f s; promised new wall m: min %.2f max %.2f' % (len(wall), min(t for t, _ in wall.values()), min(gains), max(gains)))
    sel = [r for r in adapter if r.get('event') == 'wall_selection']
    if sel:
        print('  wall selection: %d calls, %.1f s of compute in total = %.0f%% of the %.0f s mission' % (
            len(sel), sum(r['compute_wall_s'] for r in sel), 100 * sum(r['latency_sim_s'] for r in sel) / summary['elapsed_sim_s'], summary['elapsed_sim_s']))
    rej = {}
    for r in adapter:
        if r.get('event') == 'candidate_rejected':
            rej[r.get('reason')] = rej.get(r.get('reason'), 0) + 1
    print('  planner/cost candidate rejections:', rej or 'none')
