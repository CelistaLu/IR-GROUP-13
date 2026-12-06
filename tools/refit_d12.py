"""Independent offline wall fit, covering all original Blocked registrations."""
import csv,io,json,zipfile,argparse
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from d12_evidence import supplement,E
ROOT=E.parent
WORLD=ROOT/'06_experiments/mission_integration_20261124/members/sheng_lin/simulation/config/underground_blocked.sdf.xacro'

def rot(t):
    c,s=np.cos(t),np.sin(t)
    return np.array([[c,-s],[s,c]])

def walls():
    origins=[];directions=[];sizes=[]
    for model in ET.parse(WORLD).findall('.//model'):
        if not model.get('name').startswith(('loop_outer_','loop_island_','blocked_')): continue
        x,y,_,_,_,yaw=map(float,model.findtext('pose').split())
        a,b,_=map(float,model.findtext('link/collision/geometry/box/size').split())
        corners=(np.array([[-a,-b],[a,-b],[a,b],[-a,b]])/2)@rot(yaw).T+[x,y]
        edges=np.roll(corners,-1,axis=0)-corners
        lengths=np.linalg.norm(edges,axis=1)
        origins.extend(corners);directions.extend(edges/lengths[:,None]);sizes.extend(lengths)
    return np.array(origins),np.array(directions),np.array(sizes)

def fit(sample,start,geometry,scale,visible=True):
    scan=sample['scans'][1]
    if scan['stamp_ns']!=sample['image_ns']:raise ValueError('image and scan stamps differ')
    ranges=np.array(scan['ranges'],float)
    angle=scan['angle_min']+np.arange(len(ranges))*scan['angle_increment']
    points=ranges[:,None]*np.stack([np.cos(angle),np.sin(angle)],axis=1)+sample['laser_xy']
    points=points[np.isfinite(ranges)]
    a,v,length=geometry
    normal=np.column_stack([-v[:,1],v[:,0]])
    pose=start.copy()
    for it in range(50):
        local=points@rot(pose[2]).T
        p=local+pose[:2]
        dx=p[:,None,0]-a[:,0];dy=p[:,None,1]-a[:,1]
        along=dx*v[:,0]+dy*v[:,1]
        err=dx*normal[:,0]+dy*normal[:,1]
        distance2=err**2+(along-np.clip(along,0,length))**2
        if visible:
            # Match each laser ray to the first intersected wall face in the map.
            sensor=pose[:2]+rot(pose[2])@sample['laser_xy']
            rays=(p-sensor)/np.linalg.norm(p-sensor,axis=1)[:,None]
            denom=rays@normal.T
            transverse=((a-sensor)*normal).sum(axis=1)
            hit=transverse/np.where(abs(denom)>1e-8,denom,1e-8)
            length_at_hit=((sensor-a)*v).sum(axis=1)+hit*(rays@v.T)
            valid=(hit>0)&(length_at_hit>=0)&(length_at_hit<=length)&(abs(denom)>1e-8)
            hit[~valid]=np.inf
            ij=np.arange(len(p)),hit.argmin(axis=1)
            distance2[~valid]=np.inf
        else:
            ij=np.arange(len(p)),distance2.argmin(axis=1)
        n=normal[ij[1]]
        keep=(along[ij]>=0)&(along[ij]<=length[ij[1]])&(distance2[ij]<.35**2)
        res=err[ij][keep]
        jac=np.column_stack([n,local[:,0]*n[:,1]-local[:,1]*n[:,0]])[keep]
        # Cauchy loss reduces influence from obstacles outside the fitted wall set.
        weight=1/np.sqrt(1+(res/scale)**2)
        delta,_,rank,_=np.linalg.lstsq(jac*weight[:,None],-res*weight,rcond=None)
        if rank!=3:raise ValueError('degenerate fit')
        pose+=delta
        if np.linalg.norm(delta)<1e-6:break
    return pose, int((distance2[ij]<.05**2).sum()),len(points),it+1,float(np.linalg.norm(delta))

def main(out):
    samples=json.loads(supplement()['blocked_samples.json'])
    geometry=walls();result=[]
    with zipfile.ZipFile(E/'formal.zip') as z:
        ref='reference/reproduce_scores/'
        align=json.loads(z.read(ref+'alignments.json'))['blocked']
        if align['yaw']!=0:raise ValueError('unexpected alignment')
        shift=np.array([align[k] for k in 'xyz'])
        truth=json.loads(z.read(ref+'truth/blocked_front_face_centres.json'))
        for s in samples:
            rid=s['run_id']
            rows=list(csv.DictReader(io.StringIO(z.read('01_original/results/'+rid+'/targets.csv').decode())))
            row,=[r for r in rows if (r['image_ref'],r['target_id'])==(s['image_ref'],s['target_id'])]
            init=np.array(s['robot_pose'])+np.r_[shift[:2],0.]
            original=np.array([float(row[k]) for k in 'xyz'])+shift
            estimates=[]
            for scale,visible in [(.03,True),(.015,True),(.06,True),(.03,False)]:
                pose,inliers,n,it,delta=fit(s,init,geometry,scale,visible)
                new=original.copy()
                new[:2]=pose[:2]+rot(pose[2]-init[2])@(original[:2]-init[:2])
                estimates.append(new)
                if scale==.03 and visible: primary=(pose,inliers,n,it,delta)
            # Truth is consulted only here, after all fits. Retain original board identity.
            board=min([t for t in truth if t['class']==row['class_label']],key=lambda t:np.linalg.norm(original-t['position']))
            errors=[float(np.linalg.norm(v-board['position'])*100) for v in [original]+estimates]
            pose,inliers,n,it,delta=primary
            result.append(dict(run_id=rid,target_id=row['target_id'],board=board['id'],image_ref=s['image_ref'],
                initial_cm=errors[0],refit_cm=errors[1],scale_15mm_cm=errors[2],scale_60mm_cm=errors[3],nearest_face_cm=errors[4],
                robot_dx_m=float(pose[0]-init[0]),robot_dy_m=float(pose[1]-init[1]),robot_dyaw_rad=float(pose[2]-init[2]),
                wall_inliers_5cm=inliers,valid_beams=n,iterations=it,last_step=delta))
    if len(result)!=27 or len({(r['run_id'],r['board']) for r in result})!=27:raise ValueError('board coverage')
    for k,wanted in [('initial_cm',5),('refit_cm',0),('nearest_face_cm',1),('scale_15mm_cm',0),('scale_60mm_cm',0)]:
        if sum(r[k]>10 for r in result)!=wanted:raise ValueError(k+' count outside 10 cm')
    if any(r['last_step']>=1e-6 for r in result):raise ValueError('unconverged primary fit')
    with Path(out).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(result[0]),lineterminator='\n')
        w.writeheader()
        for row in result:w.writerow({k:round(v,8) if isinstance(v,float) else v for k,v in row.items()})
    for k in ('initial_cm','refit_cm','scale_15mm_cm','scale_60mm_cm','last_step'):
        a=np.array([r[k] for r in result])
        print(k,'median',np.median(a),'max',a.max(),'over 10',sum(a>10))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=ROOT/'derived/d12_refit.csv')
    main(p.parse_args().out)
