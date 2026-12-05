"""Offline loop-layout evaluation. Scene truth never enters the explorer."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy import ndimage
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from evaluate_coverage import enclosed_free
from evaluate_clearance import centre_clearance
from evaluate_efficiency import evaluate as efficiency


def scene_rectangles(scene):
    rectangles=[]; names=[]
    for model in ET.parse(scene).getroot().find('world').findall('model'):
        if model.get('name')=='ground_plane': continue
        if model.findtext('static','false').strip().lower() not in ('true','1'): continue
        pose=list(map(float,model.findtext('pose','0 0 0 0 0 0').split()))
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                if any(float(v) for v in link.findtext('pose','0 0 0 0 0 0').split()):
                    raise ValueError('Nonzero link pose requires composed geometry')
                if any(float(v) for v in collision.findtext('pose','0 0 0 0 0 0').split()):
                    raise ValueError('Nonzero collision pose requires composed geometry')
                geometry=collision.find('geometry')
                if geometry.find('box') is not None:
                    if abs(pose[3])+abs(pose[4])>1e-6: raise ValueError('Tilted box unsupported')
                    sx,sy,sz=map(float,geometry.findtext('box/size').split())
                elif geometry.find('cylinder') is not None:
                    # These supplied worlds contain horizontal x-axis pipes.
                    if abs(pose[3])>1e-6 or abs(abs(pose[4])-math.pi/2)>1e-6:
                        raise ValueError('Only supplied horizontal cylinders supported')
                    sx=float(geometry.findtext('cylinder/length'))
                    sy=2*float(geometry.findtext('cylinder/radius'))
                else: raise ValueError('Unsupported static collision geometry')
                rectangles.append((pose[0],pose[1],sx,sy,pose[5])); names.append(model.get('name'))
    if not rectangles: raise ValueError('No collision geometry')
    return rectangles,names


def raster_reference(rectangles,spawn,res=.05):
    xmin=min(x-math.hypot(sx,sy)/2 for x,y,sx,sy,a in rectangles)-1
    xmax=max(x+math.hypot(sx,sy)/2 for x,y,sx,sy,a in rectangles)+1
    ymin=min(y-math.hypot(sx,sy)/2 for x,y,sx,sy,a in rectangles)-1
    ymax=max(y+math.hypot(sx,sy)/2 for x,y,sx,sy,a in rectangles)+1
    xs=np.arange(xmin+res/2,xmax,res); ys=np.arange(ymin+res/2,ymax,res)
    x,y=np.meshgrid(xs,ys); wall=np.zeros(x.shape,bool)
    for cx,cy,sx,sy,a in rectangles:
        dx=x-cx;dy=y-cy;c,s=math.cos(a),math.sin(a)
        wall|=(abs(c*dx+s*dy)<=sx/2)&(abs(-s*dx+c*dy)<=sy/2)
    seed_rc=(int((spawn[1]-ymin)/res),int((spawn[0]-xmin)/res))
    inside=enclosed_free(wall,seed_rc)
    safe=inside&(ndimage.distance_transform_edt(~wall)*res>=.23)
    if not safe[seed_rc]: raise ValueError('Spawn lacks required clearance')
    seed=np.zeros_like(safe); seed[seed_rc]=True
    safe=ndimage.binary_propagation(seed,mask=safe)
    return x,y,wall,inside,safe,(xmin,xmin+len(xs)*res,ymin,ymin+len(ys)*res)


def evaluate(folder,scene,truth_path=None,spawn=(-4.5,0),prefix='final'):
    folder=Path(folder); grid=np.load(folder/f'{prefix}_map.npy')
    meta=json.loads((folder/f'{prefix}_map.json').read_text())
    rectangles,names=scene_rectangles(scene)
    x,y,wall,inside,safe,extent=raster_reference(rectangles,spawn)
    q=meta['orientation']; yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
    dx=x-spawn[0]-meta['origin'][0];dy=y-spawn[1]-meta['origin'][1]
    cols=np.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/meta['resolution']).astype(int)
    rows=np.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/meta['resolution']).astype(int)
    valid=(rows>=0)&(cols>=0)&(rows<grid.shape[0])&(cols<grid.shape[1])
    seen=np.full(x.shape,-1);seen[valid]=grid[rows[valid],cols[valid]];known=seen>=0
    result=dict(scene=scene,spawn_world=list(spawn),collision_models=len(names),
        reference_interior_area_m2=float(inside.sum()*.05**2),
        reachable_center_area_m2=float(safe.sum()*.05**2),
        interior_known_fraction=float(known[inside].mean()),
        reachable_center_known_fraction=float(known[safe].mean()),
        interior_unknown_area_m2=float((inside&~known).sum()*.05**2),
        alignment='Fixed known spawn translation, no fitted registration. Initial yaw=0.',
        definition='0.05m grid, enclosed spawn-connected free area minus static collision footprints; centre reachability uses 0.23m margin. Inner island and equipment excluded. Horizontal cylinders use exact planar rectangular footprints. Single run; not statistical strategy comparison.')
    missing=inside&~known
    missing_points=np.column_stack((x[missing],y[missing]))
    if len(missing_points):
        distances=centre_clearance(missing_points,rectangles)
        result['unknown_max_distance_to_obstacle_m']=float(distances.max())
        result['unknown_fraction_within_0_1m_of_obstacle']=float((distances<=.1).mean())
    result['unknown_reachable_center_area_m2']=float((safe&~known).sum()*.05**2)
    trajectory=[]; truth=[]
    if (folder/'run.json').exists() and prefix=='final':
        run=json.loads((folder/'run.json').read_text()); samples=run['samples'];events=run['events']
        results=[e for e in events if e['event']=='goal_result']
        active=False; overlaps=0
        for e in events:
            if e['event']=='goal_sent': overlaps+=int(active);active=True
            elif e['event'] in ('goal_result','cancel'): active=False
        result.update(termination=run['reason'],elapsed_stop_s=events[-1]['elapsed_wall_s'] if events else None,
            goals_succeeded=sum(e['status']==4 and e['error']==0 for e in results),
            goals_failed=sum(e['status']!=4 or e['error']!=0 for e in results),
            goals_cancelled=sum(e['event']=='cancel' for e in events),overlapping_goals=overlaps,
            efficiency=efficiency(run))
        trajectory=np.array([[s['x']+spawn[0],s['y']+spawn[1]] for s in samples])
        if truth_path:
            truth=[json.loads(line) for line in Path(truth_path).read_text().splitlines() if line.strip()]
            truth=[p for p in truth if samples[0]['sim_time_s']<=p['sim_time_s']<=samples[-1]['sim_time_s']]
        times=np.array([p['sim_time_s'] for p in truth]);errors=[]
        for i,s in enumerate(samples):
            if not len(times): break
            n=int(np.argmin(abs(times-s['sim_time_s'])))
            if abs(times[n]-s['sim_time_s'])<=.3:
                errors.append(math.hypot(trajectory[i,0]-truth[n].get('x',0),trajectory[i,1]-truth[n].get('y',0)))
        result['matched_pose_samples']=len(errors)
        result['pose_rmse_m']=float(np.sqrt(np.mean(np.square(errors)))) if errors else None
        if truth:
            margin=centre_clearance(np.array([[p.get('x',0),p.get('y',0)] for p in truth]),rectangles)
            result['sampled_minimum_centre_clearance_m']=float(margin.min())
            result['sampled_fraction_below_0_23m']=float((margin<.23).mean())
        gaps=[s['odom_to_base_stamp_s']-s['map_to_odom_stamp_s'] for s in samples
              if s.get('odom_to_base_stamp_s') is not None and s.get('map_to_odom_stamp_s') is not None]
        result['tf_stamp_max_gap_s']=max(gaps) if gaps else None
    (folder/f'{prefix}_layout_evaluation.json').write_text(json.dumps(result,indent=2))
    picture=np.zeros(x.shape,int);picture[wall]=1;picture[inside&known]=2;picture[inside&~known]=3
    fig,ax=plt.subplots(figsize=(10,8))
    ax.imshow(picture,origin='lower',extent=extent,cmap=ListedColormap(['white','#555555','#c2e2ee','#f48253']),vmin=0,vmax=3)
    if len(trajectory): ax.plot(trajectory[:,0],trajectory[:,1],color='#145cab',linewidth=1,label='SLAM trajectory');ax.legend()
    ax.set(xlabel='World x (m)',ylabel='World y (m)',title=f'{Path(scene).stem}\nInterior known {result["interior_known_fraction"]:.2%}; reachable known {result["reachable_center_known_fraction"]:.2%}')
    fig.tight_layout();fig.savefig(folder/f'{prefix}_layout.png',dpi=140);plt.close(fig)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('scene');p.add_argument('--truth')
    p.add_argument('--spawn-x',type=float,default=-4.5);p.add_argument('--spawn-y',type=float,default=0)
    p.add_argument('--prefix',default='final');a=p.parse_args()
    print(json.dumps(evaluate(a.folder,a.scene,a.truth,(a.spawn_x,a.spawn_y),a.prefix),indent=2))
