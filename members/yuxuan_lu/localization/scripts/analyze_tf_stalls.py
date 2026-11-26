#!/usr/bin/env python3
"""Correlate passive recorder gaps without claiming publisher-side causation."""
import argparse
from collections import Counter
import json
from pathlib import Path


def receipt_gaps(rows, threshold=.2):
    return [dict(start_sim_s=a['sim_s'], end_sim_s=b['sim_s'],
                 start_monotonic_s=a['monotonic_s'], end_monotonic_s=b['monotonic_s'],
                 gap_wall_s=b['monotonic_s']-a['monotonic_s'],
                 gap_sim_s=b['sim_s']-a['sim_s'])
            for a, b in zip(rows, rows[1:]) if b['monotonic_s']-a['monotonic_s'] > threshold]


def max_gap(rows):
    return max((b['monotonic_s']-a['monotonic_s'] for a, b in zip(rows, rows[1:])), default=None)


def stamp_plateaus(rows, threshold=.5):
    plateaus = []
    start = None
    previous = None
    for row in rows:
        if start is None or row['stamp_s'] != start['stamp_s']:
            if start is not None and previous['monotonic_s']-start['monotonic_s'] > threshold:
                plateaus.append(dict(start_sim_s=start['sim_s'], end_sim_s=previous['sim_s'],
                    stamp_s=start['stamp_s'], duration_wall_s=previous['monotonic_s']-start['monotonic_s']))
            start = row
        previous = row
    if start is not None and previous['monotonic_s']-start['monotonic_s'] > threshold:
        plateaus.append(dict(start_sim_s=start['sim_s'], end_sim_s=previous['sim_s'],
            stamp_s=start['stamp_s'], duration_wall_s=previous['monotonic_s']-start['monotonic_s']))
    return plateaus


def analyze(path):
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    tf = {edge: [r for r in rows if r['kind'] == 'tf' and r['edge'] == edge]
          for edge in ('map->odom', 'odom->base_footprint')}
    others = {kind: [r for r in rows if r['kind'] == kind]
              for kind in ('scan', 'slam_pose', 'clock', 'heartbeat', 'cpu', 'image_tf')}
    result = {'path': str(path), 'counts': dict(Counter(r['kind'] for r in rows)),
              'receipt_gap_threshold_wall_s': .2,
              'warning': 'Receiver gaps cannot alone prove publisher stopped; no independent position truth.',
              'edges': {}, 'clock_steps': [], 'map_gap_correlations': []}
    if others['heartbeat']:
        first, last = others['heartbeat'][0], others['heartbeat'][-1]
        duration = last['monotonic_s']-first['monotonic_s']
        result['observed_duration'] = dict(wall_s=duration, sim_s=last['sim_s']-first['sim_s'],
            average_sim_to_wall_ratio=(last['sim_s']-first['sim_s'])/duration if duration else None)
    for edge, items in tf.items():
        ages = sorted(r['sim_s']-r['stamp_s'] for r in items)
        result['edges'][edge] = dict(count=len(items), max_receipt_gap_wall_s=max_gap(items),
            publisher_gids=[list(gid) for gid in sorted(set(tuple(r['publisher_gid']) for r in items
                                                          if r['publisher_gid'] is not None))],
            per_message_publisher_gid_available=bool(items) and all(r['publisher_gid'] is not None for r in items),
            gaps=receipt_gaps(items), unchanged_stamp_over_half_second=stamp_plateaus(items),
            signed_age_s=dict(min=ages[0], median=ages[len(ages)//2], max=ages[-1]) if ages else None)
    result['input_max_gaps_wall_s'] = {kind: max_gap(others[kind]) for kind in ('scan', 'slam_pose', 'clock', 'heartbeat')}
    # Ignore startup explicitly, retain all raw rows. This is availability, not geometric accuracy.
    image_rows = [r for r in others['image_tf'] if r['sim_s'] >= 5.]
    result['image_tf_after_sim_5s'] = {target: dict(total=len(image_rows),
        unavailable=sum(not r['checks'][target]['ok'] for r in image_rows)) for target in ('map', 'odom')}
    for a, b in zip(others['heartbeat'], others['heartbeat'][1:]):
        wall = (b['wall_ns']-a['wall_ns'])/1e9
        mono = b['monotonic_s']-a['monotonic_s']
        if abs(wall-mono) > .1:
            result['clock_steps'].append(dict(sim_s=b['sim_s'], wall_delta_s=wall,
                                              monotonic_delta_s=mono, discrepancy_s=wall-mono))
    for gap in result['edges']['map->odom']['gaps']:
        lo, hi = gap['start_monotonic_s'], gap['end_monotonic_s']
        item = dict(gap)
        item['received_during_gap'] = {kind: sum(lo < r['monotonic_s'] < hi for r in items)
            for kind, items in {**others, 'odom_tf': tf['odom->base_footprint']}.items()}
        samples = [r for r in others['cpu'] if lo-.25 <= r['monotonic_s'] <= hi+.25]
        if samples:
            item['thread_wait_states'] = dict(Counter(t['wchan'] for r in samples for t in r['tasks']))
            if len(samples) > 1:
                hz = next(r['clock_ticks'] for r in rows if r['kind'] == 'start')
                ticks = lambda r: r['process']['utime_ticks'] + r['process']['stime_ticks']
                duration = samples[-1]['monotonic_s']-samples[0]['monotonic_s']
                item['slam_cpu_percent_one_core'] = 100*(ticks(samples[-1])-ticks(samples[0]))/hz/duration
        result['map_gap_correlations'].append(item)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    results = [analyze(path) for path in sorted(args.root.glob('*_diagnostic/events.jsonl'))]
    destination = args.root / 'tf_analysis.json'
    destination.write_text(json.dumps(results, indent=2) + '\n')
    print(json.dumps(results, indent=2))
    if not results:
        raise SystemExit('No diagnostic events found')


if __name__ == '__main__':
    main()
