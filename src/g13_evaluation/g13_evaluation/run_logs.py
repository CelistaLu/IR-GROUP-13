"""Bookkeeping only: these checks do not evaluate robot mission correctness."""
import csv
import json
import math
import re
from itertools import product
from pathlib import Path

EVENT_FIELDS = ['sim_time_s', 'run_id', 'event', 'reason']
TARGET_FIELDS = ['marker_id', 'confirmed_sim_time_s', 'map_x_m', 'map_y_m', 'frame_id', 'image_ref']
END_REASONS = {'mission_complete_claimed', 'time_limit', 'frontier_exhausted', 'stalled', 'fault_abort'}
STRATEGIES = ('baseline', 'reassessment')


def planned_runs():
    """A schedule, not results. D must implement the seeded noise process."""
    rows = []
    for layout, start, seed in product(('branching_rooms', 'loops', 'blocked_branches'), (0, 1), (0, 1, 2)):
        pair_id = f'{layout}_start{start}_seed{seed}'
        for strategy in STRATEGIES:
            rows.append(dict(pair_id=pair_id, run_id=f'{pair_id}_{strategy}', layout=layout,
                             start_index=start, measurement_noise_seed=seed, strategy=strategy))
    return rows


def write_plan(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = planned_runs()
    with path.open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return path


def prepare_run(root, run_id, strategy):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,99}', run_id):
        raise ValueError('run_id must be a safe 1–100 character identifier')
    if strategy not in STRATEGIES:
        raise ValueError('unknown strategy')
    path = Path(root) / run_id
    path.mkdir(parents=True, exist_ok=False)
    meta = dict(schema_version=1, run_id=run_id, strategy=strategy, status='prepared',
                clock='simulation', git_commit=None, config_sha256=None, time_budget_s=None,
                required_ids=None, noise_source=None, measurement_noise_seed=None)
    (path / 'metadata.json').write_text(json.dumps(meta, indent=2) + '\n', encoding='utf-8')
    for filename, fields in [('events.csv', EVENT_FIELDS), ('targets.csv', TARGET_FIELDS)]:
        with (path / filename).open('x', newline='', encoding='utf-8') as stream:
            csv.writer(stream).writerow(fields)
    return path


def read_csv(path, fields):
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != fields:
            raise ValueError(f'{path.name}: expected columns {fields}')
        rows = list(reader)
    if any(None in row or any(value is None for value in row.values()) for row in rows):
        raise ValueError(f'{path.name}: malformed row')
    return rows


def number(value, label):
    try:
        result = float(value)
    except (ValueError, TypeError) as exc:
        raise ValueError(f'{label}: invalid number') from exc
    if not math.isfinite(result):
        raise ValueError(f'{label}: non-finite number')
    return result


def validate_run(path):
    """Raise ValueError for incomplete/malformed logs; return timing, never success."""
    path = Path(path)
    meta = json.loads((path / 'metadata.json').read_text(encoding='utf-8'))
    if meta.get('schema_version') != 1 or meta.get('clock') != 'simulation':
        raise ValueError('unsupported metadata schema or clock')
    if meta.get('status') != 'recorded':
        raise ValueError('run has not been recorded; prepared files are not results')
    if meta.get('strategy') not in STRATEGIES or meta.get('run_id') != path.name:
        raise ValueError('invalid strategy or run_id')
    if not re.fullmatch(r'[0-9a-f]{40,64}', str(meta.get('git_commit', ''))):
        raise ValueError('missing commit provenance')
    if not re.fullmatch(r'[0-9a-f]{64}', str(meta.get('config_sha256', ''))):
        raise ValueError('missing configuration checksum')
    budget = number(meta.get('time_budget_s'), 'time_budget_s')
    if budget <= 0:
        raise ValueError('time budget must be positive')
    required = meta.get('required_ids')
    if not isinstance(required, list) or not required or any(type(x) is not int or x < 0 for x in required):
        raise ValueError('required_ids must be a nonempty list of nonnegative integers')
    if len(set(required)) != len(required):
        raise ValueError('duplicate required IDs')
    rows = read_csv(path / 'events.csv', EVENT_FIELDS)
    if not rows:
        raise ValueError('empty event log')
    times = [number(row['sim_time_s'], 'event time') for row in rows]
    if times[0] < 0 or any(b < a for a, b in zip(times, times[1:])):
        raise ValueError('event times must be nonnegative and monotonic')
    if any(row['run_id'] != meta['run_id'] for row in rows):
        raise ValueError('event run_id mismatch')
    indices = {}
    for event in ('mission_started', 'stop_triggered', 'stopped'):
        found = [i for i, row in enumerate(rows) if row['event'] == event]
        if len(found) != 1:
            raise ValueError(f'expected exactly one {event}')
        indices[event] = found[0]
    start, end, stopped = (indices[x] for x in ('mission_started', 'stop_triggered', 'stopped'))
    if not start < end < stopped:
        raise ValueError('invalid mission event order')
    reason = rows[end]['reason']
    if reason not in END_REASONS:
        raise ValueError('unknown end reason')
    targets = read_csv(path / 'targets.csv', TARGET_FIELDS)
    seen = set()
    for row in targets:
        try:
            marker = int(row['marker_id'])
        except ValueError as exc:
            raise ValueError('invalid marker ID') from exc
        if marker not in required or marker in seen:
            raise ValueError('unexpected or duplicate target ID')
        seen.add(marker)
        stamp = number(row['confirmed_sim_time_s'], 'confirmation time')
        if not times[start] <= stamp <= times[end]:
            raise ValueError('confirmation outside mission interval')
        for coordinate in ('map_x_m', 'map_y_m'):
            number(row[coordinate], coordinate)
        if row['frame_id'] != 'map' or not row['image_ref'].strip():
            raise ValueError('target needs map frame and image evidence reference')
    elapsed = times[end] - times[start]
    if reason == 'mission_complete_claimed':
        if seen != set(required) or elapsed > budget:
            raise ValueError('completion claimed without all target records within budget')
    if reason == 'time_limit' and elapsed < budget:
        raise ValueError('time limit claimed before budget elapsed')
    return dict(run_id=meta['run_id'], end_reason=reason,
                task_elapsed_s=elapsed, stop_response_s=times[stopped] - times[end],
                recorded_target_count=len(seen), evaluated_success=None)
