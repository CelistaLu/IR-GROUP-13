#!/usr/bin/env python3
"""OFFLINE ONLY: certify preserved content and the sealed northern chamber."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from blocked_camera import camera_translation

ROOT = Path(__file__).resolve().parents[1]

def check():
    old = ET.parse(ROOT/'config/underground_loop_obstacles_signs.sdf.xacro').getroot()
    new = ET.parse(ROOT/'config/underground_blocked.sdf.xacro').getroot()
    world = new.find('world')
    models = {m.get('name'):m for m in world.findall('model')}
    added = {'blocked_ring','blocked_north_branch','partial_rubble'}
    assert added <= models.keys(), 'Missing added obstacles'
    def canonical(e):
        return (e.tag,sorted(e.attrib.items()),(e.text or '').strip(),tuple(canonical(c) for c in e))
    for name in added:
        assert models[name].find('link/collision') is not None
        world.remove(models[name])
    assert canonical(old) == canonical(new), 'Original world content changed'
    def pose(e):
        p=e.find('pose')
        assert p is None or not p.attrib, 'Unsupported relative pose'
        return list(map(float,p.text.split())) if p is not None else [0.0]*6
    def box(name):
        m=models[name]; p=pose(m); link=m.find('link'); c=link.find('collision')
        assert pose(link) == [0.0]*6 and pose(c) == [0.0]*6
        assert abs(p[3])+abs(p[4]) < 1e-8
        assert abs(math.sin(2*p[5])) < 1e-8, 'Expected axis-aligned world box'
        size=list(map(float,c.findtext('geometry/box/size').split()))
        co,si=abs(math.cos(p[5])),abs(math.sin(p[5]))
        half=[(co*size[0]+si*size[1])/2,(si*size[0]+co*size[1])/2,size[2]/2]
        return [[p[i]-half[i],p[i]+half[i]] for i in range(3)]
    left,right,cap,bar=[box(k) for k in ['loop_outer_12','loop_outer_10','loop_outer_11','blocked_north_branch']]
    inner=[left[0][1],right[0][0],bar[1][1],cap[1][0]]
    assert inner[0] < inner[1] and inner[2] < inner[3]
    def overlap(a,b):
        return min(a[1],b[1])-max(a[0],b[0])
    assert bar[0][0] <= left[0][0] and bar[0][1] >= right[0][1]
    for side in [left,right]:
        assert overlap(side[1],bar[1]) > 0 and overlap(side[1],cap[1]) > 0
        assert overlap(side[0],cap[0]) > 0
    ring,outer,inner_wall=[box(k) for k in ['blocked_ring','loop_outer_00','loop_island_00']]
    assert ring[1][0] <= outer[1][0]+1e-8
    assert ring[1][1] >= inner_wall[1][1]-1e-8
    assert overlap(ring[0],outer[0]) > 0 and overlap(ring[0],inner_wall[0]) > 0
    assert ring[2][0] <= 1e-8 and ring[2][1] >= 0.9-1e-8
    target=box('loop_sign_valve_02')
    assert inner[0] < target[0][0] < target[0][1] < inner[1]
    assert inner[2] < target[1][0] < target[1][1] < inner[3]
    camera_z_max=camera_translation(ROOT/'config/tb3_rgb.sdf.xacro')[2]+0.02
    occluder_height=min(v[2][1] for v in [left,right,bar,cap])
    assert all(v[2][0] <= 1e-8 for v in [left,right,bar,cap])
    assert max(target[2][1],camera_z_max) < occluder_height
    signs=json.loads((ROOT/'config/underground_loop_signs.json').read_text())
    assert len(signs)==6 and {s['class'] for s in signs}=={'EXIT','VALVE','ELECTRIC'}
    assert len({s['id'] for s in signs})==6
    for s in signs:
        p=pose(models[s['id']])
        assert all(abs(p[i]-s['position'][i])<1e-8 for i in range(3))
        assert abs(p[5]-s['yaw'])<1e-8
    files=['config/underground_loop_obstacles_signs.sdf.xacro','config/underground_blocked.sdf.xacro',
           'config/tb3_rgb.sdf.xacro','config/tb3_demo.yaml','config/underground_loop_signs.json']
    return {'pass':True,'offline_only':True,'original_world_preserved':True,'added_collision_models':sorted(added),
            'lower_barrier_world_bounds':ring,'lower_barrier_overlaps_both_walls':True,'north_inner_xy_bounds':inner,'target_world_bounds':target,
            'camera_height_upper_bound_m':camera_z_max,'minimum_occluder_height_m':occluder_height,
            'assumptions':['Fixed camera on upright ground robot; base_link z <= 0.02 m',
                           'Static opaque walls and barrier; no teleportation or flight'],
            'conclusion':'Northern VALVE is physically isolated and optically occluded from accessible ground space',
            'not_proven':['Nav2 rejection for an already-known-free interior goal','Autonomous mission termination'],
            'targets':signs,'sha256':{f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files}}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    result=check();a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['targets','sha256']}))

if __name__=='__main__':
    main()
