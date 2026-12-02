"""Translate Ceres' glog wall timestamps to ROS simulation / mission seconds."""
from bisect import bisect_left
from datetime import datetime
import json
import re


SOLVE = re.compile(r'\bW(\d{8} \d\d:\d\d:\d\d\.\d+)\s+\d+ preprocessor\.cc:67\].*\bnum_threads\b')
STATE = re.compile(r'\[INFO\] \[(\d+\.\d+)\] \[g13_mission\]: (\{.*\})')


def mission_clock_pairs(path):
    pairs = []
    for line in path.read_text(errors='replace').splitlines():
        match = STATE.search(line)
        if match:
            msg = json.loads(match[2])
            if 'at' in msg:
                pairs.append((float(match[1]), float(msg['at'])))
    return pairs


def interpolate(pairs, value, inverse=False):
    samples = [(sim, wall) for wall, sim in pairs] if inverse else pairs
    if not samples or value < samples[0][0] or value > samples[-1][0]:
        return None
    index = bisect_left(samples, (value, -float('inf')))
    x, y = samples[index]
    if x == value:
        return y
    old_x, old_y = samples[index-1]
    return old_y + (y-old_y)*(value-old_x)/(x-old_x)


def ceres_events(launch_log, clock_pairs, mission_start, mission_end=None):
    """Keep every solve, with explicit null when the clocks do not bracket it."""
    events = []
    for line in launch_log.read_text(errors='replace').splitlines():
        match = SOLVE.search(line)
        if not match or (line.startswith('[') and 'slam_toolbox' not in line):
            continue
        # glog prints the local civil time of the host on which SLAM ran.
        wall = datetime.strptime(match[1], '%Y%m%d %H:%M:%S.%f').timestamp()
        sim = interpolate(clock_pairs, wall)
        offset = sim-mission_start if sim is not None and mission_start is not None else None
        events.append(dict(wall_time_s=wall, sim_time_s=sim, mission_time_s=offset,
                           during_mission=None if offset is None else
                           offset >= 0 and (mission_end is None or sim <= mission_end)))
    return events
