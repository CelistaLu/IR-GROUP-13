"""Offline truth-based evaluation; never imported by the exploration node."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

parser=argparse.ArgumentParser()
parser.add_argument('run'); parser.add_argument('truth'); parser.add_argument('scene')
args=parser.parse_args(); folder=Path(args.run)
run=json.loads((folder/'run.json').read_text())
truth=[json.loads(line) for line in Path(args.truth).read_text().splitlines() if line.strip()]
meta=json.loads((folder/'final_map.json').read_text()); grid=np.load(folder/'final_map.npy')
samples=run['samples']; events=run['events']
times=np.array([t['sim_time_s'] for t in truth]); errors=[]; matches=[]
for s in samples:
    if not len(times): break
    index=int(np.argmin(abs(times-s['sim_time_s'])))
    if abs(times[index]-s['sim_time_s'])>.3: continue
    t=truth[index]
    error=math.hypot(s['x']-2-t.get('x',0),s['y']-t.get('y',0))
    errors.append(error); matches.append((s,t))

walls=[]
for model in ET.parse(args.scene).getroot().find('world').findall('model'):
    if not model.get('name','').startswith('branch_wall_'): continue
    pose=list(map(float,model.findtext('pose').split()))
    size=list(map(float,model.findtext('link/collision/geometry/box/size').split()))
    walls.append((pose[0],pose[1],size[0],size[1],pose[5]))

def points(mask):
    row,col=np.where(mask); res=meta['resolution']; q=meta['orientation']
    yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
    x=(col+.5)*res; y=(row+.5)*res
    return np.column_stack((meta['origin'][0]+np.cos(yaw)*x-np.sin(yaw)*y-2,
                            meta['origin'][1]+np.sin(yaw)*x+np.cos(yaw)*y))

occupied=points(grid>=65); free=points((grid>=0)&(grid<=20))
nearest=np.full(len(occupied),np.inf); free_in_wall=np.zeros(len(free),bool)
for x,y,sx,sy,yaw in walls:
    c,s=math.cos(yaw),math.sin(yaw)
    for p,is_occupied in [(occupied,True),(free,False)]:
        dx=p[:,0]-x; dy=p[:,1]-y
        lx=c*dx+s*dy; ly=-s*dx+c*dy
        if is_occupied:
            qx=abs(lx)-sx/2; qy=abs(ly)-sy/2
            sdf=np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0)
            nearest=np.minimum(nearest,abs(sdf))
        else:
            free_in_wall |= (abs(lx)<max(0,sx/2-.05)) & (abs(ly)<max(0,sy/2-.05))

active=False; rule_violations=0
for e in events:
    if e['event']=='goal_sent':
        rule_violations+=int(active); active=True
    elif e['event'] in ('goal_result','cancel'): active=False
results=[e for e in events if e['event']=='goal_result']
truth_path=np.array([[t.get('x',0),t.get('y',0)] for t in truth])
truth_distance=float(np.linalg.norm(np.diff(truth_path,axis=0),axis=1).sum()) if len(truth_path)>1 else 0.
summary={
 'termination':run['reason'], 'goals_sent':sum(e['event']=='goal_sent' for e in events),
 'goals_succeeded':sum(e['status']==4 for e in results),
 'goals_failed':sum(e['status']!=4 for e in results),
 'goals_cancelled':sum(e['event']=='cancel' and e['acknowledged'] for e in events),
 'baseline_overlap_violations':rule_violations,'odom_distance_m':run['distance_m'],
 'gazebo_recorded_distance_m':truth_distance,
 'initial_known_area_m2':samples[0]['known_area_m2'] if samples else None,
 'final_known_area_m2':float((grid>=0).sum()*meta['resolution']**2),
 'matched_pose_samples':len(errors),
 'pose_rmse_m':float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
 'pose_max_error_m':max(errors) if errors else None,
 'occupied_cells':len(occupied),
 'occupied_to_wall_median_m':float(np.median(nearest)) if len(nearest) else None,
 'occupied_to_wall_p95_m':float(np.percentile(nearest,95)) if len(nearest) else None,
 'occupied_within_0_10m_of_wall_fraction':float(np.mean(nearest<=.1)) if len(nearest) else None,
 'free_inside_wall_interior_fraction':float(free_in_wall.mean()) if len(free_in_wall) else None,
 'alignment':'Fixed known spawn alignment for this test only: world_x=map_x-2, world_y=map_y; no fitted registration',
 'limits':'One scene/run; pose samples matched within 0.3 simulation seconds; wall metric is one-sided for observed cells, not whole-world coverage. Signs are not included in wall geometry.'
}
tf_gaps=[s['odom_to_base_stamp_s']-s['map_to_odom_stamp_s'] for s in samples
         if s.get('odom_to_base_stamp_s') is not None and s.get('map_to_odom_stamp_s') is not None]
if tf_gaps:
    summary['tf_diagnostics']={
        'sample_count':len(tf_gaps),
        'odom_minus_map_stamp_median_s':float(np.median(tf_gaps)),
        'odom_minus_map_stamp_max_s':float(max(tf_gaps)),
        'fraction_map_stamp_covers_odom':float(np.mean(np.asarray(tf_gaps)<=0)),
        'note':'Latest stamps received by evaluator; diagnostic only, not a proof of every controller lookup.'}
(folder/'evaluation.json').write_text(json.dumps(summary,indent=2))
fig,axes=plt.subplots(1,2,figsize=(12,6))
for x,y,sx,sy,yaw in walls:
    corners=np.array([[-sx/2,-sy/2],[sx/2,-sy/2],[sx/2,sy/2],[-sx/2,sy/2]])
    rotation=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    axes[0].add_patch(Polygon(corners@rotation.T+[x,y],facecolor='#dddddd',edgecolor='#555555'))
axes[0].scatter(occupied[:,0],occupied[:,1],s=2,c='#d55035',label='SLAM occupied cells')
if samples: axes[0].plot([s['x']-2 for s in samples],[s['y'] for s in samples],color='#1565c0',label='SLAM robot trajectory')
if truth: axes[0].plot([s.get('x',0) for s in truth],[s.get('y',0) for s in truth],'--',color='#2e7d32',label='Gazebo truth')
axes[0].set(aspect='equal',xlabel='World x (m)',ylabel='World y (m)',title='Observed map and independent scene truth')
axes[0].legend(fontsize=8)
if samples: axes[1].plot([s['elapsed_wall_s'] for s in samples],[s['known_area_m2'] for s in samples])
axes[1].set(xlabel='Wall time (s)',ylabel='Known map area (m²)',title='Baseline map growth')
axes[1].grid(alpha=.3); fig.tight_layout(); fig.savefig(folder/'validation.png',dpi=150)
print(json.dumps(summary,indent=2))
