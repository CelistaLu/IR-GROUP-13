"""Summarize closed online recording and diagnostics after the simulator has exited."""
import argparse
import csv
import json
from pathlib import Path

import yaml
from slam_ceres import ceres_events, interpolate, mission_clock_pairs


TOPICS = ('/scan', '/tf', '/tf_static', '/clock', '/odom')


def bag_info(folder):
    meta = yaml.safe_load((folder/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {row['topic_metadata']['name']: row['message_count'] for row in meta['topics_with_message_count']}
    return dict(path=folder.name, storage_id=meta['storage_identifier'], preset='zstd_fast', topics=counts,
                start_wall_s=meta['starting_time']['nanoseconds_since_epoch']/1e9,
                duration_s=meta['duration']['nanoseconds']/1e9,
                size_bytes=sum(p.stat().st_size for p in folder.rglob('*') if p.is_file()))


def collect(logs, summary, record):
    metrics = {}
    samples = logs/'slam_clock_samples.csv'
    if samples.exists():
        with samples.open(newline='') as stream:
            pairs = [(float(row['wall_s']), float(row['sim_s'])) for row in csv.DictReader(stream)]
    else:
        pairs = mission_clock_pairs(logs/'mission.log')
    sim_start, sim_end = summary.get('start_sim_time'), summary.get('end_sim_time')
    solves = ceres_events(logs/'launch.log', pairs, sim_start, sim_end)
    metrics.update(ceres_count=len(solves), ceres_events=solves)
    if sim_start is not None and sim_end is not None:
        start, end = interpolate(pairs, sim_start, inverse=True), interpolate(pairs, sim_end, inverse=True)
        metrics['wall_elapsed_s'] = end-start if start is not None and end is not None else None
        metrics['real_time_factor'] = (sim_end-sim_start)/(end-start) if metrics['wall_elapsed_s'] else None
    if (logs/'slam_graph.json').is_file():
        metrics.update(json.loads((logs/'slam_graph.json').read_text()))
    result = {'slam_metrics': metrics}
    if record:
        try:
            info = bag_info(logs/'slam_inputs')
            missing = [topic for topic in TOPICS if not info['topics'].get(topic)]
            if missing:
                result['record_error'] = f'Missing required messages on {missing}'
            result['slam_inputs'] = info
        except (OSError, KeyError, ValueError) as exc:
            result['record_error'] = str(exc)
        params = logs/'slam_actual_params.json'
        if not params.exists() or json.loads(params.read_text()).get('mismatches'):
            result['parameter_error'] = 'missing active parameter snapshot or seven-key mismatch'
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('logs', type=Path)
    parser.add_argument('summary', type=Path)
    parser.add_argument('--record', action='store_true')
    args = parser.parse_args()
    report = collect(args.logs, json.loads(args.summary.read_text()) if args.summary.is_file() else {}, args.record)
    print(json.dumps(report, allow_nan=False))
