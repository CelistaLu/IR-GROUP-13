"""Compare both fitted poses on the same recorded E04 scan without using sign truth."""
import json,zipfile
import numpy as np
from refit_d12 import E,supplement,walls,fit,rot

def compare():
    sample,=[s for s in json.loads(supplement()['blocked_samples.json'])
             if s['run_id']=='d_v4_blocked_proposed_02' and s['target_id']=='C_ELECTRIC_2']
    with zipfile.ZipFile(E/'formal.zip') as z:
        start=json.loads(z.read('reference/reproduce_scores/alignments.json'))['blocked']
    init=np.array(sample['robot_pose'])+[start['x'],start['y'],0]
    s=sample['scans'][1]
    ranges=np.array(s['ranges'],float)
    keep=np.isfinite(ranges)
    angles=(s['angle_min']+np.arange(len(ranges))*s['angle_increment'])[keep]
    ranges=ranges[keep]
    geo=walls()
    a,v,length=geo
    normal=np.column_stack([-v[:,1],v[:,0]])
    result={}
    for mode in (False,True):
        pose=fit(sample,init,geo,.03,mode)[0]
        origin=pose[:2]+rot(pose[2])@sample['laser_xy']
        rays=np.column_stack([np.cos(angles+pose[2]),np.sin(angles+pose[2])])
        denom=rays@normal.T
        hits=((a-origin)*normal).sum(1)/np.where(abs(denom)>1e-8,denom,1e-8)
        along=((origin-a)*v).sum(1)+hits*(rays@v.T)
        hits[(hits<=0)|(abs(denom)<=1e-8)|(along<0)|(along>length)]=np.inf
        residual=np.abs(ranges-hits.min(axis=1))
        result['first_hit' if mode else 'nearest_face']=dict(beams=len(ranges),within_5cm=int(np.count_nonzero(residual<=.05)),median_range_error_cm=round(float(np.median(residual)*100),3))
    return result
if __name__=='__main__':
    print(json.dumps(compare(),indent=2))
