"""Bounded residual observation candidates, using the online map only.

Unknown wall-adjacent cells are observation targets, never navigation goals.
"""
import math
import numpy as np
from scipy import ndimage
try:
    from .frontier_core import Candidate, grid_to_world, reachable_geometry, world_to_grid
except ImportError:
    from frontier_core import Candidate, grid_to_world, reachable_geometry, world_to_grid


def clear_view(data, start, end):
    """Conservative grid supercover: segment up to unknown endpoint is free.

    Check both side cells when crossing a grid corner, preventing sight through
    diagonally touching walls. Unknown cells before the endpoint also block.
    """
    r,c=map(int,start); er,ec=map(int,end)
    dr,dc=er-r,ec-c; sr=int(np.sign(dr)); sc=int(np.sign(dc))
    tr=.5/abs(dr) if dr else math.inf; tc=.5/abs(dc) if dc else math.inf
    dtr=1/abs(dr) if dr else math.inf; dtc=1/abs(dc) if dc else math.inf
    def free(rr,cc):
        return 0<=rr<data.shape[0] and 0<=cc<data.shape[1] and 0<=data[rr,cc]<=20
    while (r,c)!=(er,ec):
        if abs(tr-tc)<1e-10:
            if not free(r+sr,c) or not free(r,c+sc): return False
            r+=sr; c+=sc; tr+=dtr; tc+=dtc
        elif tr<tc: r+=sr; tr+=dtr
        else: c+=sc; tc+=dtc
        if (r,c)!=(er,ec) and not free(r,c): return False
    return True


def find_cleanup_viewpoints(data,resolution,origin,robot_xy,*,clearance=.23,
                           view_clearance=.35,max_range=1.5,min_distance=.65,
                           spacing=.6,max_candidates=24,wall_edges_only=False):
    free,margin,distances=reachable_geometry(data,resolution,origin,robot_xy,clearance)
    adjacent=(data<0)&ndimage.binary_dilation(free,structure=ndimage.generate_binary_structure(2,1))
    if wall_edges_only:
        # Opportunistic cleanup must not replace ordinary open-space frontiers.
        # Only unknown edges close to observed obstacles qualify.
        adjacent &= margin < clearance
    targets=np.argwhere(adjacent)
    info={'cleanup_unknown_edge_cells':int(len(targets)), 'cleanup_viewpoints':0}
    if not len(targets) or not (distances>=0).any(): return [],info
    near=ndimage.distance_transform_edt(~adjacent)*resolution<=max_range
    choices=np.argwhere((distances>=0)&(margin>=max(view_clearance,clearance))&near)
    # Spatial subsampling bounds expensive visibility queries without using truth.
    stride=max(1,round(.20/resolution)); candidates=[]
    for r,c in choices:
        if r%stride or c%stride: continue
        x,y=grid_to_world(c,r,resolution,origin)
        if math.hypot(x-robot_xy[0],y-robot_xy[1])<min_distance: continue
        nearby=targets[np.hypot(targets[:,0]-r,targets[:,1]-c)*resolution<=max_range]
        visible=[(rr,cc) for rr,cc in nearby if clear_view(data,(r,c),(rr,cc))]
        if not visible: continue
        cr,cc=np.mean(visible,axis=0); tx,ty=grid_to_world(cc,cr,resolution,origin)
        gain=len(visible)*resolution**2; travel=float(distances[r,c]*resolution)
        open_unknown=any(margin[rr,cc]>=clearance for rr,cc in visible)
        candidates.append(Candidate(x,y,math.atan2(ty-y,tx-x),len(visible),travel,
                                    gain/(1+travel),gain,'cleanup',False,open_unknown))
    candidates.sort(key=lambda c:(-c.score,c.x,c.y))
    result=[]
    for c in candidates:
        if all(math.hypot(c.x-p.x,c.y-p.y)>=spacing for p in result): result.append(c)
        if len(result)>=max_candidates: break
    info['cleanup_viewpoints']=len(result)
    return result,info


def local_first(candidates, local_distance=3.0):
    """Finish nearby observation opportunities before crossing the map.

    Keep distant candidates as fallbacks: no coverage target is deleted merely
    because its gain is small. Existing gain/distance ranking resolves each tier.
    """
    return sorted(candidates,key=lambda c:(c.travel_distance>local_distance,
                                         -c.score,c.travel_distance,c.x,c.y))


def on_route_cleanup(candidates, destination, data, resolution, origin, *,
                     clearance=.23,local_distance=3.,max_detour=1.):
    """Bound additional distance using known-safe grid routes, not straight lines."""
    _,_,remaining=reachable_geometry(data,resolution,origin,
                                     (destination.x,destination.y),clearance)
    result=[]
    for c in candidates:
        if c.travel_distance>local_distance: continue
        col,row=world_to_grid(c.x,c.y,resolution,origin)
        if not (0<=row<remaining.shape[0] and 0<=col<remaining.shape[1]): continue
        if remaining[row,col]<0: continue
        extra=max(0.,c.travel_distance+remaining[row,col]*resolution-destination.travel_distance)
        if extra<=max_detour+1e-6: result.append(c)
    return local_first(result,local_distance)
