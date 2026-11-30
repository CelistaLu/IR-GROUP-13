"""Offline common diagnostics. Repeated corridors are not automatically waste."""
import argparse
import json
import math
from pathlib import Path


def evaluate(run):
    samples=run['samples']; events=run['events']
    seen={}; current=None; repeated=False; distance=repeat_distance=0.
    # Interpolate the 1 Hz pose trace; count length within a revisited 0.25 m
    # cell only if its previous entry was at least 5 seconds earlier.
    for a,b in zip(samples,samples[1:]):
        length=math.hypot(b['x']-a['x'],b['y']-a['y'])
        steps=max(1,math.ceil(length/.025))
        for i in range(1,steps+1):
            f=i/steps; x=a['x']+f*(b['x']-a['x']); y=a['y']+f*(b['y']-a['y'])
            t=a['elapsed_wall_s']+f*(b['elapsed_wall_s']-a['elapsed_wall_s'])
            cell=(math.floor(x/.25),math.floor(y/.25))
            if cell!=current:
                repeated=cell in seen and t-seen[cell]>=5
                seen[cell]=t; current=cell
            distance+=length/steps
            if repeated: repeat_distance+=length/steps
    goals=[e for e in events if e['event']=='goal_sent']
    returns=sum(any(math.hypot(g['x']-p['x'],g['y']-p['y'])<.65 for p in goals[:i])
                for i,g in enumerate(goals))
    instrumented=any(e['event']=='viewpoint_observed' for e in events)
    observed=[e for e in events if e['event']=='viewpoint_observed' and e['fresh_map'] and e['succeeded']
              and e.get('observed_gain_m2') is not None]
    cleanup=[e for e in events if e['event']=='viewpoint_observed' and e.get('kind')=='cleanup']
    return dict(duration_s=samples[-1]['elapsed_wall_s'] if samples else None,
        odom_distance_m=run['distance_m'],sampled_path_m=distance,
        revisited_cell_distance_m=repeat_distance,
        revisited_cell_distance_fraction=repeat_distance/distance if distance else 0,
        goals_near_previous_goal=returns,goals_sent=len(goals),
        fresh_successful_viewpoints=len(observed),
        cleanup_successful_viewpoints=sum(e.get('kind')=='cleanup' for e in observed),
        cleanup_attempted_viewpoints=len(cleanup),
        cleanup_opportunistic_viewpoints=sum(e.get('opportunistic',False) for e in cleanup),
        cleanup_travel_m=sum(e['travel_m'] for e in cleanup),
        cleanup_long_low_gain_visits=sum(e['travel_m']>=5 and
            e.get('observed_gain_m2') is not None and e['observed_gain_m2']<.12 for e in cleanup),
        low_gain_regular_viewpoints=sum(e['observed_gain_m2']<.12 for e in observed if e.get('kind')!='cleanup') if instrumented else None,
        low_gain_viewpoints=sum(e['observed_gain_m2']<.12 for e in observed) if instrumented else None,
        low_gain_viewpoint_travel_m=sum(e['travel_m'] for e in observed if e['observed_gain_m2']<.12) if instrumented else None,
        definition='0.25m cells, >=5s between entries, interpolated 1Hz SLAM poses; includes necessary corridor returns. Local gain uses 0.1m probes for regular goals and 0.05m probes for cleanup, within 1.5m. Overall low gain <0.12m2 includes intentionally small cleanup gains; report cleanup separately. Old runs lack local gain instrumentation.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('folders',nargs='+'); args=parser.parse_args()
    for name in args.folders:
        folder=Path(name); result=evaluate(json.loads((folder/'run.json').read_text()))
        (folder/'efficiency.json').write_text(json.dumps(result,indent=2))
        print(name, json.dumps(result))
