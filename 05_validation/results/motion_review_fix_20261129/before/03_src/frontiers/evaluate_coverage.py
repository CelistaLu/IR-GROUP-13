"""Offline indoor coverage against scene geometry. Never an exploration input."""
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


def enclosed_free(wall_mask, seed_rc):
    inside=ndimage.binary_fill_holes(wall_mask)&~wall_mask
    seed=np.zeros(wall_mask.shape,bool)
    if not inside[seed_rc]: raise ValueError('Spawn is not in an enclosed scene interior')
    seed[seed_rc]=True
    return ndimage.binary_propagation(seed,mask=inside)


def evaluate(folder, scene, prefix='final'):
    folder=Path(folder); grid=np.load(folder/f'{prefix}_map.npy')
    meta=json.loads((folder/f'{prefix}_map.json').read_text())
    walls=[]
    for model in ET.parse(scene).getroot().find('world').findall('model'):
        if not model.get('name','').startswith('branch_wall_'): continue
        pose=list(map(float,model.findtext('pose').split()))
        size=list(map(float,model.findtext('link/collision/geometry/box/size').split()))
        walls.append((pose[0],pose[1],size[0],size[1],pose[5]))
    # Conservative bounds enclose every rotated wall plus one metre outside.
    xmin=min(x-math.hypot(sx,sy)/2 for x,y,sx,sy,a in walls)-1
    xmax=max(x+math.hypot(sx,sy)/2 for x,y,sx,sy,a in walls)+1
    ymin=min(y-math.hypot(sx,sy)/2 for x,y,sx,sy,a in walls)-1
    ymax=max(y+math.hypot(sx,sy)/2 for x,y,sx,sy,a in walls)+1
    res=.05
    xs=np.arange(xmin+res/2,xmax,res); ys=np.arange(ymin+res/2,ymax,res)
    x,y=np.meshgrid(xs,ys); wall=np.zeros(x.shape,bool)
    for cx,cy,sx,sy,a in walls:
        dx=x-cx;dy=y-cy;c=math.cos(a);s=math.sin(a)
        wall|=(abs(c*dx+s*dy)<=sx/2)&(abs(-s*dx+c*dy)<=sy/2)
    seed_rc=(int((0-ymin)/res),int((-2-xmin)/res))
    inside=enclosed_free(wall,seed_rc)
    clearance=ndimage.distance_transform_edt(~wall)*res
    safe=inside&(clearance>=.23)
    seed=np.zeros_like(safe);seed[seed_rc]=True
    safe=ndimage.binary_propagation(seed,mask=safe)
    q=meta['orientation']; a=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
    dx=x+2-meta['origin'][0];dy=y-meta['origin'][1]
    cols=np.floor((math.cos(a)*dx+math.sin(a)*dy)/meta['resolution']).astype(int)
    rows=np.floor((-math.sin(a)*dx+math.cos(a)*dy)/meta['resolution']).astype(int)
    valid=(rows>=0)&(rows<grid.shape[0])&(cols>=0)&(cols<grid.shape[1])
    seen=np.full(x.shape,-1,dtype=int);seen[valid]=grid[rows[valid],cols[valid]]
    known=seen>=0
    map_free=(grid>=0)&(grid<=20)
    map_edge=(grid<0)&ndimage.binary_dilation(map_free,structure=ndimage.generate_binary_structure(2,1))
    at_edge=np.zeros(x.shape,bool); at_edge[valid]=map_edge[rows[valid],cols[valid]]
    missing_mask=inside&~known
    groups,n=ndimage.label(inside&~known)
    missing=[]
    for i in range(1,n+1):
        group=groups==i
        missing.append({'area_m2':float(group.sum()*res**2),'world_x':float(x[group].mean()),'world_y':float(y[group].mean())})
    summary={
        'reference_resolution_m':res,'reference_interior_area_m2':float(inside.sum()*res**2),
        'interior_known_fraction':float(known[inside].mean()),
        'interior_unknown_area_m2':float((inside&~known).sum()*res**2),
        'unknown_within_0_10m_of_true_wall_m2':float((missing_mask&(clearance<=.10)).sum()*res**2),
        'unknown_within_0_23m_of_true_wall_m2':float((missing_mask&(clearance<=.23)).sum()*res**2),
        'unknown_at_online_free_unknown_edge_m2':float((missing_mask&at_edge).sum()*res**2),
        'reachable_center_area_m2':float(safe.sum()*res**2),
        'reachable_center_known_fraction':float(known[safe].mean()),
        'reachable_center_free_fraction':float(((seen>=0)&(seen<=20))[safe].mean()),
        'largest_unknown_patches':sorted(missing,key=lambda r:-r['area_m2'])[:8],
        'definition':'Scene wall boxes rasterized at 0.05m; flood-filled enclosed free component containing spawn. Reachable centers have >=0.23m wall clearance. Fixed map/world spawn alignment, not fitted. Known includes occupied and free; this is cell coverage, not proof every physical point is observed.'
    }
    (folder/f'{prefix}_coverage.json').write_text(json.dumps(summary,indent=2))
    picture=np.zeros(x.shape,int);picture[wall]=1;picture[inside&known]=2;picture[inside&~known]=3
    fig,ax=plt.subplots(figsize=(8,7))
    ax.imshow(picture,origin='lower',extent=(xmin,xmin+len(xs)*res,ymin,ymin+len(ys)*res),
              cmap=ListedColormap(['white','#555555','#b6d9ed','#ef7750']),vmin=0,vmax=3,interpolation='nearest')
    ax.set(xlabel='World x (m)',ylabel='World y (m)',
           title=f'Known interior: {summary["interior_known_fraction"]:.2%}\nBlue: known; orange: unobserved; gray: walls')
    fig.tight_layout();fig.savefig(folder/f'{prefix}_coverage.png',dpi=150);plt.close(fig)
    return summary

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('folder');parser.add_argument('scene')
    parser.add_argument('--prefix',default='final');args=parser.parse_args()
    print(json.dumps(evaluate(args.folder,args.scene,args.prefix),indent=2))
