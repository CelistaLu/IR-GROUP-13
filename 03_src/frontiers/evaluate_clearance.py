"""Offline sampled robot-centre clearance against scene wall rectangles."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


def centre_clearance(points,walls):
    best=np.full(len(points),np.inf)
    for x,y,sx,sy,yaw in walls:
        dx=points[:,0]-x; dy=points[:,1]-y; c,s=math.cos(yaw),math.sin(yaw)
        qx=np.abs(c*dx+s*dy)-sx/2; qy=np.abs(-s*dx+c*dy)-sy/2
        signed=np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0)
        best=np.minimum(best,signed)
    return best


if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('folder'); parser.add_argument('truth'); parser.add_argument('scene')
    args=parser.parse_args(); folder=Path(args.folder); run=json.loads((folder/'run.json').read_text())
    samples=run['samples']; start=samples[0]['sim_time_s']; end=samples[-1]['sim_time_s']
    truth=[json.loads(line) for line in Path(args.truth).read_text().splitlines() if line.strip()]
    truth=[p for p in truth if start<=p['sim_time_s']<=end]
    walls=[]
    for m in ET.parse(args.scene).getroot().find('world').findall('model'):
        if not m.get('name','').startswith('branch_wall_'): continue
        pose=list(map(float,m.findtext('pose').split())); size=list(map(float,m.findtext('link/collision/geometry/box/size').split()))
        walls.append((pose[0],pose[1],size[0],size[1],pose[5]))
    source='Gazebo truth'
    if truth: points=np.array([[p.get('x',0),p.get('y',0)] for p in truth])
    else:
        source='SLAM estimate with fixed spawn alignment (no independent truth)'
        points=np.array([[s['x']-2,s['y']] for s in samples])
    margin=centre_clearance(points,walls)
    summary=dict(source=source,samples=len(points),minimum_centre_clearance_m=float(margin.min()),
                 fraction_below_0_23m=float((margin<.23).mean()),
                 note='Sampled centre-to-wall distance, not continuous swept-footprint collision proof. Other scene objects are not included.')
    (folder/'clearance.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))
