"""Replay B poses on each saved final SLAM grid. Truth is used solely for sign scoring."""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
C = HERE.parents[2]
sys.path.insert(0, str(C / '03_src'))
from frontiers.wall_view import WallSettings, WallViews, point_visible


HISTORY = ('cp_branch_01', 'cp_loop_01', 'cp_loop_02', 'tf_clockfix_01', 'tf_clockfix_02')
RESERVE_S = 60.  # Unallocated 10% of the mission budget.


def jsonl(file):
    with file.open(encoding='utf-8') as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def signs(scene):
    source = HERE.parent / 'class_position_20261129/offline_inputs'
    align = json.loads((source / f'{scene}_alignment.json').read_text())
    if align['yaw'] != 0:
        raise ValueError('Historical sign scoring expects the documented zero-yaw alignment')
    checks = json.loads((source/'provenance.json').read_text())['scenes'][scene]['checks']
    result = {}
    for item in checks:
        x,y = item['face_world'][:2]
        ox,oy = item['json_origin'][:2]
        length = math.hypot(x-ox,y-oy)
        result[item['id']] = ((x-align['x'], y-align['y']), ((x-ox)/length,(y-oy)/length))
    return result


def historical_log(run):
    return HERE.parent / ('class_position_20261129' if run.startswith('cp_') else 'tf_clock_fix_verify_20261129') / run


def poses_and_health(run, archive):
    result = C / 'results' / run
    summary = json.loads((result/'summary.json').read_text())
    with (archive/'b_telemetry'/run/'poses.csv').open(newline='') as stream:
        rows = sorted(csv.DictReader(stream), key=lambda row: float(row['stamp']))
    stamps = [float(r['stamp']) for r in rows]
    health = [r for r in jsonl(result/'telemetry.jsonl') if 'health' in r]
    health_times = [r['at'] for r in health]
    gates = list(jsonl(result/'events.jsonl'))
    images = []
    source = archive.parent / (run + '_diagnostic/events.jsonl')
    if source.exists():
        images = sorted((r['sim_s'], r['image_stamp_s']) for r in jsonl(source) if r['kind']=='image_tf')
    else:
        images = sorted((r['at'], r['image_stamp']) for r in jsonl(result/'telemetry.jsonl')
                        if r.get('event')=='camera_view_pose')
    image_times = [r[0] for r in images]
    samples = []
    for tick in gates:
        t = tick['at']
        if tick['kind'] != 'TICK' or not summary['start_sim_time'] <= t <= summary['end_sim_time']:
            continue
        index = bisect_right(stamps, t)-1
        if index < 0 or rows[index]['map_valid'] != 'True' or t-stamps[index] > .25:
            continue
        row = rows[index]
        p = (float(row['map_x']), float(row['map_y']), 2*math.atan2(float(row['map_qz']),float(row['map_qw'])))
        h = bisect_right(health_times, t)-1
        fresh = h >= 0 and t-health_times[h] <= 2 and not any('camera' in s for s in health[h]['health'])
        if images:
            i = bisect_right(image_times,t)-1
            fresh = fresh and i >= 0 and 0 <= t-images[i][1] <= 2
        samples.append((t, p, fresh))
    captures = []
    for arrival, exposure in images:
        index = bisect_right(stamps, exposure)-1
        if (index < 0 or not summary['start_sim_time'] <= exposure <= summary['end_sim_time']
                or rows[index]['map_valid'] != 'True' or exposure-stamps[index]>.25 or not 0<=arrival-exposure<=2):
            continue
        row=rows[index]
        captures.append((exposure,(float(row['map_x']),float(row['map_y']),
                                   2*math.atan2(float(row['map_qz']),float(row['map_qw'])))))
    return summary, rows, samples, captures


def motion_costs(summary, rows, ops):
    starts = {r['token']:r for r in ops if r['event']=='sent'}
    travel = {r['token']:r['travel_m'] for r in ops if r['event']=='viewpoint_observed'}
    nav_times, distances, spin_overheads, intervals, commissioning, nontravel = [],[],[],[],[],[]
    for r in ops:
        if r['event']!='finished' or r['token'] not in starts:
            continue
        start = starts[r['token']]['at']
        if r['kind']=='spin':
            intervals.append((start,r['at']))
        if r['status']!=4 or r['error']!=0 or r['cancel_requested']:
            continue
        if r['kind']=='nav' and travel.get(r['token'],0) > .1:
            distances.append(travel[r['token']])
            nav_times.append(r['at']-start)
            samples=[(float(o['stamp']),abs(float(o['linear']))) for o in rows if start<=float(o['stamp'])<=r['at']]
            nontravel.append(sum(tb-ta for (ta,va),(tb,vb) in zip(samples,samples[1:]) if (va+vb)/2 < .03))
        if r['kind']=='spin':
            spin_overheads.append(max(0.,r['at']-start-2*math.pi))
            next_nav = next((s for s in ops if s['event']=='sent' and s['at']>r['at']),None)
            if next_nav and next_nav['kind']=='nav':
                commissioning.append(next_nav['at']-r['at'])
    spin_radians=0.
    for a,b in intervals:
        w=[(float(r['stamp']), abs(float(r['angular']))) for r in rows if a <= float(r['stamp']) <= b]
        spin_radians+=sum((tb-ta)*(wa+wb)/2 for (ta,wa),(tb,wb) in zip(w,w[1:]))
    return dict(nav_speed_m_s=sum(distances)/(sum(nav_times)-sum(nontravel)),
                nav_fixed_s=median(nontravel), nav_fit_n=len(distances),
                median_leg_m=median(distances),
                full_spin_fixed_s=median(spin_overheads), selection_overhead_s=median(commissioning),
                old_spin_rad=spin_radians, historical_s=summary['elapsed_sim_s'])


def evaluate(run, archive, forecast=True):
    result = C / 'results' / run
    summary, odom, samples, captures = poses_and_health(run,archive)
    grid = np.load(result/'final_map.npy')
    meta = json.loads((result/'final_map.json').read_text())
    ori = meta['orientation']
    origin = (*meta['origin'], 2*math.atan2(ori[2],ori[3]))
    resolution = meta['resolution']
    settings = WallSettings()
    views = WallViews(settings)
    views.update_map(grid, resolution, origin, samples[0][1][:2])
    locations = signs(summary['scene'])
    qualified = {key:[] for key in locations}
    for t,p,fresh in samples:
        views.observe(p,fresh)
        if fresh:
            for key,(xy,normal) in locations.items():
                if point_visible(grid,resolution,origin,p,xy,normal,settings):
                    qualified[key].append(t)
    actual = views.summary()
    captured = WallViews(settings)
    captured.update_map(grid,resolution,origin,samples[0][1][:2])
    frame_signs={key:0 for key in locations}
    for _,p in captures:
        captured.observe(p,True)
        for key,(xy,normal) in locations.items():
            frame_signs[key]+=int(point_visible(grid,resolution,origin,p,xy,normal,settings))
    record = dict(run=run,scene=summary['scene'],map=str(result.name)+'/final_map.npy',
                  pose_ticks=len(samples),camera_fresh_ticks=sum(f for _,_,f in samples),actual=actual,
                  camera_source='C health + timestamped captures (historical B image_tf is subsampled)',
                  sampled_frames=len(captures),frame_only_coverage=captured.summary(),frame_only_signs=frame_signs,
                  signs={k:dict(ticks=len(v),first_s=v[0] if v else None) for k,v in qualified.items()})
    if not forecast:
        return record
    cost=motion_costs(summary,odom,list(jsonl(result/'nav_goals.jsonl')))
    p=samples[-1][1]
    goals=[]
    while len(goals) < 40:
        candidates=views.candidates(p[:2],clearance=.23)
        if not candidates:
            break
        candidate=candidates[0]
        if not views.claim(candidate):
            raise ValueError('Planner proposed an already exhausted pose')
        count=max(1,math.ceil(abs(candidate.arc_rad)/(.5*.2)))
        for tick in range(count+1):
            p=(candidate.x,candidate.y,candidate.yaw+candidate.arc_rad*tick/count)
            views.observe(p,True)
        views.finish(candidate,swept=True)
        goals.append(dict(x=candidate.x,y=candidate.y,start_yaw=candidate.yaw,
                          path_m=candidate.travel_distance,expected_m=candidate.expected_wall_length_m,
                          arc_rad=candidate.arc_rad))
    path=sum(g['path_m'] for g in goals)
    wall_secs=path/cost['nav_speed_m_s']+sum(cost['nav_fixed_s']+abs(g['arc_rad'])/.5+
               cost['selection_overhead_s']+cost['full_spin_fixed_s'] for g in goals)
    extra_old_sweep=cost['old_spin_rad']*(1/.5-1/1.)
    # CP histories each had two triggers. Scenario: two alignments, one extra
    # window at the stop, one later revisit that detours two typical successful legs.
    align_s=math.radians(33)/.5+cost['full_spin_fixed_s']+1.
    retry_s=math.radians(8)/.5+cost['full_spin_fixed_s']+1.+10.
    revisit_s=2*cost['median_leg_m']/cost['nav_speed_m_s']+2*cost['nav_fixed_s']+1.+align_s+10.
    sign_s=2*align_s+retry_s+revisit_s
    if summary['confirmation_attempts']==0:  # Clock-fix exploration had no detectors.
        sign_s+=2*(1.+10.)
    forecast_s=cost['historical_s']+2*math.pi/.5+cost['full_spin_fixed_s']+extra_old_sweep+wall_secs+sign_s
    record.update(cost=cost,goals=goals,ideal_after=views.summary(),extra_path_m=path,
                  wall_phase_s=wall_secs,sign_scenario_s=sign_s,forecast_s=forecast_s,reserve_s=RESERVE_S,
                  forecast_with_reserve_s=forecast_s+RESERVE_S)
    return record


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--run')
    parser.add_argument('--log-root',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    report=[]
    for run in ([args.run] if args.run else HISTORY):
        report.append(evaluate(run,args.log_root/run if args.log_root else historical_log(run),not args.run))
        r=report[-1]
        print(run,r['actual'],len(r.get('goals',[])),r.get('forecast_with_reserve_s'),
              sum(s['ticks']>0 for s in r['signs'].values()),flush=True)
    with args.output.open('x',encoding='utf-8') as out:
        json.dump(report,out,indent=2)
