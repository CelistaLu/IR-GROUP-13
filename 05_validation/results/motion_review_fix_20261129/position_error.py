"""Offline: viewing geometry at each registration, and whether the error is along the sight line (range) or across it."""
import importlib.util, json, math, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent; C = HERE.parents[2]
spec = importlib.util.spec_from_file_location('oe', HERE.parent / 'motion_update_20261129/offline_estimate.py'); oe = importlib.util.module_from_spec(spec); spec.loader.exec_module(oe)
for run in sys.argv[1:]:
    res = C / 'results' / run
    scene = json.loads((res / 'summary.json').read_text())['scene']; truth = oe.signs(scene)
    starts = [r for r in map(json.loads, (res / 'nav_goals.jsonl').read_text().splitlines()) if r['event'] == 'confirmation_started']
    print('=====', run)
    for rec in json.loads((res / 'targets.json').read_text())['records']:
        cls = rec['class_label']
        d, key = min((math.hypot(rec['x'] - xy[0], rec['y'] - xy[1]), k) for k, (xy, n) in truth.items() if cls.lower() in k.lower())
        (tx, ty), (nx, ny) = truth[key]
        win = [r for r in starts if r['target_id'] == rec['target_id'] and r['at'] <= rec['first_confirmed_at']][-1]
        x, y, yaw = win['robot_pose']; cx = x + .064 * math.cos(yaw) + .047 * math.sin(yaw); cy = y + .064 * math.sin(yaw) - .047 * math.cos(yaw)
        rng = math.hypot(tx - cx, ty - cy); ux, uy = (tx - cx) / rng, (ty - cy) / rng
        ex, ey = rec['x'] - tx, rec['y'] - ty
        obliq = math.degrees(math.acos(max(-1, min(1, ((cx - tx) * nx + (cy - ty) * ny) / rng))))
        print('  %-13s error %.3f m  (along sight line %+.3f, across %+.3f) | viewed from %.2f m, %4.1f deg off head-on' % (
            rec['target_id'], d, ex * ux + ey * uy, -ex * uy + ey * ux, rng, obliq))
