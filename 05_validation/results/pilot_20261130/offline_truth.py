"""Offline pilot evaluation. Reads completed run artifacts; never import into runtime."""
import argparse
from collections import Counter
from dataclasses import dataclass, fields
import json
import math
from pathlib import Path
from statistics import median
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
sys.path.insert(0, str(WORKSPACE / '03_src'))
from frontiers.wall_view import WallSettings, point_visible


@dataclass(frozen=True)
class Face:
    board_id: str
    label: str
    xy: tuple[float, float]
    normal: tuple[float, float]


def read_json(path):
    return json.loads(path.read_bytes())


def faces(world, context):
    """Convert the sign board's front-face centre into map using the recorded spawn."""
    sx, sy, _, syaw = context['spawn_world_xyz_yaw']
    c, s = math.cos(syaw), math.sin(syaw)
    scene = ET.parse(world).getroot().find('world')
    result = []
    for board_id, label in zip(context['required_ids'], context['required_classes'], strict=True):
        model = scene.find(f"model[@name='{board_id}']")
        graphic = model.find("link[@name='sign']/visual[@name='graphic']")
        x, y, _, roll, pitch, yaw = map(float, model.findtext('pose').split())
        gx, dy, dz, *angles = map(float, graphic.findtext('pose').split())
        box = model.find("link[@name='sign']/collision[@name='board']")
        thickness, _, _ = map(float, box.findtext('geometry/box/size').split())
        offset = thickness / 2
        if box.find('pose') is not None or any((roll, pitch, dy, dz, *angles)) or not 0 < offset <= gx:
            raise ValueError(f'Unexpected sign geometry for {board_id}')
        if Path(graphic.findtext('geometry/mesh/uri')).stem != label:
            raise ValueError(f'Scenario and world disagree about the class of {board_id}')
        dx, dy = x + offset * math.cos(yaw) - sx, y + offset * math.sin(yaw) - sy
        result.append(Face(board_id, label, (c*dx+s*dy, -s*dx+c*dy),
                           (math.cos(yaw-syaw), math.sin(yaw-syaw))))
    return result


def evaluate(run, log_root, simulation=None):
    result_dir = WORKSPACE / 'results' / run
    log_dir = log_root / run
    summary = result_dir / 'summary.json'
    metadata = log_dir / 'b_telemetry' / run / 'metadata.json'
    report = {'run': run, 'registered_vs_truth': None, 'signs_with_good_view': None}
    if not summary.is_file() or not metadata.is_file():
        report['unavailable'] = 'summary or B run metadata absent'
        return report

    summary = read_json(summary)
    b_context = read_json(metadata)['context']
    if summary['spawn_pose'] != b_context['spawn_world_xyz_yaw'] or summary['scene'] != b_context['scenario']:
        raise ValueError('C and B disagree on scenario or spawn')
    world = (simulation or log_dir / 'simulation') / b_context['world_file']
    boards = faces(world, b_context)
    report['world_source'] = str(world.relative_to(WORKSPACE))
    report['world_from_map_spawn_xyz_yaw'] = b_context['spawn_world_xyz_yaw']
    report['truth_board_count'] = len(boards)

    target_file = result_dir / 'targets.json'
    if target_file.is_file():
        checks = []
        for item in read_json(target_file)['records']:
            if item['frame_id'] != 'map':
                raise ValueError('Registered target must be in map')
            xy = item['x'], item['y']
            board = min((b for b in boards if b.label == item['class_label']), key=lambda b: math.dist(b.xy, xy))
            checks.append({'target_id': item['target_id'], 'class': item['class_label'],
                           'nearest_same_class_board': board.board_id, 'horizontal_error_m': math.dist(board.xy, xy)})
        errors = [row['horizontal_error_m'] for row in checks]
        assigned = Counter(row['nearest_same_class_board'] for row in checks)
        report.update(registered_vs_truth=checks, horizontal_error_median_m=median(errors) if errors else None,
                      horizontal_error_max_m=max(errors, default=None),
                      duplicate_nearest_board_ids=[k for k, n in assigned.items() if n > 1])

    paths = [result_dir / name for name in ('final_map.npy', 'final_map.json', 'telemetry.jsonl', 'run_context.json')]
    if not all(path.is_file() for path in paths):
        report['view_unavailable'] = 'final map, frame log or parameter metadata absent'
        return report
    grid = np.load(paths[0], allow_pickle=False)
    meta = read_json(paths[1])
    q = meta['orientation']
    origin = (*meta['origin'], 2*math.atan2(q[2], q[3]))
    params = read_json(paths[3])['parameters']
    settings = WallSettings(**{f.name: params[f'wall.{f.name}'] for f in fields(WallSettings)
                               if f.name not in ('cam_x', 'cam_y')},
                            cam_x=params['camera.forward_m'], cam_y=params['camera.left_m'])
    first_seen = {}
    count = 0
    with paths[2].open(encoding='utf-8') as stream:
        for line in stream:
            frame = json.loads(line)
            if frame.get('event') != 'camera_view_pose':
                continue
            stamp = frame['image_stamp']
            if not summary['start_sim_time'] <= stamp <= summary['end_sim_time']:
                continue
            count += 1
            for board in boards:
                if board.board_id not in first_seen and point_visible(
                        grid, meta['resolution'], origin, frame['robot_pose'], board.xy, board.normal, settings):
                    first_seen[board.board_id] = stamp - summary['start_sim_time']
    report['camera_frames_evaluated'] = count
    if not count:
        report['view_unavailable'] = 'no eligible timestamped camera poses'
    else:
        report['signs_with_good_view'] = {'count': len(first_seen), 'of': len(boards),
                                          'first_seen_mission_s': first_seen}
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run')
    parser.add_argument('--log-root', type=Path, default=HERE / 'runs')
    parser.add_argument('--simulation', type=Path, help='Archived fixture override for a historical cross-check')
    args = parser.parse_args()
    print(json.dumps(evaluate(args.run, args.log_root.resolve(),
                              args.simulation.resolve() if args.simulation else None),
                     indent=2, allow_nan=False))
