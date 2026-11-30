"""Shared viewpoint generation, scoring and visit memory; no strategy switching.

Inputs are online occupancy grids and observed navigation outcomes only.
Baseline and future Proposed must use this same API and parameter set.
"""
from dataclasses import dataclass, replace
import math
import numpy as np
try:
    from .frontier_core import find_frontiers, world_to_grid
    from .frontier_cleanup import find_cleanup_viewpoints, local_first, on_route_cleanup
except ImportError:  # Existing standalone harness/tests.
    from frontier_core import find_frontiers, world_to_grid
    from frontier_cleanup import find_cleanup_viewpoints, local_first, on_route_cleanup


@dataclass(frozen=True)
class FrontierSettings:
    clearance: float = .23
    min_goal_distance: float = .65
    candidate_spacing: float = .65
    gain_radius: float = 1.5
    minimum_gain_m2: float = .12
    visit_radius: float = .65
    local_change_m2: float = .20
    low_gain_m2: float = .12
    max_low_gain_visits: int = 2
    cooldown_s: float = 30.
    cleanup_view_clearance: float = .35
    cleanup_max_attempts: int = 6
    cleanup_no_gain_limit: int = 2
    cleanup_local_distance: float = 3.
    cleanup_departure_distance: float = 4.
    cleanup_max_route_detour: float = 1.
    cleanup_opportunistic_limit: int = 2
    cleanup_low_gain_max_distance: float = 4.
    cleanup_wall_travel_budget: float = 10.


def visible_unknown_area(data, resolution, origin, xy, radius):
    """72 bounded rays: stop at known obstacles. Unknown space is only a proxy.

    It is NOT a prediction of ground-truth visibility or target discovery.
    Unique sampled grid cells prevent counting a cell once per intersecting ray.
    """
    c,r = world_to_grid(*xy,resolution,origin)
    angles = np.arange(72)*2*math.pi/72
    steps = np.arange(1, int(radius/resolution)+1)
    cols = np.rint(c+np.cos(angles[:,None])*steps).astype(int)
    rows = np.rint(r+np.sin(angles[:,None])*steps).astype(int)
    valid=(rows>=0)&(cols>=0)&(rows<data.shape[0])&(cols<data.shape[1])
    values=np.full(rows.shape,-1); values[valid]=data[rows[valid],cols[valid]]
    visible=np.cumsum(values>20,axis=1)==0
    points=np.stack((rows,cols),axis=-1)[visible&(values<0)]
    return float(len(np.unique(points,axis=0))*resolution**2)


def local_evidence(data, resolution, origin, xy, radius=1.5, step=.1):
    """Fixed map-frame probes survive map resizing/origin shifts (0.1 m grid)."""
    offsets=np.arange(-radius,radius+.001,step)
    dx,dy=np.meshgrid(offsets,offsets); inside=dx*dx+dy*dy<=radius*radius
    x,y=xy[0]+dx[inside],xy[1]+dy[inside]
    a,b=x-origin[0],y-origin[1]; co,si=math.cos(origin[2]),math.sin(origin[2])
    cols=np.floor((co*a+si*b)/resolution).astype(int)
    rows=np.floor((-si*a+co*b)/resolution).astype(int)
    valid=(rows>=0)&(cols>=0)&(rows<data.shape[0])&(cols<data.shape[1])
    known=np.zeros(rows.shape,dtype=bool)
    known[valid]=data[rows[valid],cols[valid]]>=0
    return known


class FrontierSelector:
    def __init__(self, settings=None):
        self.settings=settings or FrontierSettings()
        self.visits=[]
        self.cooldowns=[]
        self.cleanup_attempts=[]
        self.cleanup_no_gain=0
        self.cleanup_opportunistic_attempts=0
        self.cleanup_wall_travel_m=0.

    def cleanup_cost_reason(self, candidate, path_distance=None):
        """Cost gates only apply to wall-edge observations, never normal goals.

        Visible unknown away from observed obstacles is protected. This online
        proxy is deliberately conservative; it is not ground-truth coverage.
        """
        if candidate.kind!='cleanup' or candidate.protects_open_unknown: return None
        distance=candidate.travel_distance if path_distance is None else path_distance
        if candidate.expected_gain_m2<self.settings.low_gain_m2 and distance>self.settings.cleanup_low_gain_max_distance:
            return 'low_gain_long_trip'
        if self.cleanup_wall_travel_m+distance>self.settings.cleanup_wall_travel_budget:
            return 'wall_cleanup_budget'
        return None

    def defer(self, candidate, now):
        if candidate.kind in ('wall_view', 'revisit'):
            return
        self.cooldowns.append((candidate.x,candidate.y,now+self.settings.cooldown_s))
        if candidate.kind=='cleanup':
            self.cleanup_attempts.append((candidate.x,candidate.y))
            self.cleanup_opportunistic_attempts+=int(candidate.opportunistic)

    def begin(self, candidate, data, resolution, origin):
        if candidate.kind in ('wall_view', 'revisit'):
            return None
        return local_evidence(data,resolution,origin,(candidate.x,candidate.y),
                              step=.05 if candidate.kind=='cleanup' else .1)

    def finish(self, candidate, before, data, resolution, origin, now, succeeded,
               observation_valid=True,travel_m=None):
        if candidate.kind in ('wall_view', 'revisit'):
            return None
        evidence=self.begin(candidate,data,resolution,origin)
        step=.05 if candidate.kind=='cleanup' else .1
        gain=float(np.count_nonzero(evidence & ~before)*step**2) if observation_valid else None
        # Standard history keeps the same probe grid regardless of viewpoint kind.
        history_evidence=local_evidence(data,resolution,origin,(candidate.x,candidate.y))
        self.visits.append(dict(x=candidate.x,y=candidate.y,evidence=history_evidence,
                                low_gain=gain is not None and gain<self.settings.low_gain_m2,
                                succeeded=succeeded))
        if candidate.kind=='cleanup':
            if not candidate.protects_open_unknown:
                distance=candidate.travel_distance if travel_m is None else travel_m
                self.cleanup_wall_travel_m+=max(0.,float(distance))
            if gain is None or gain<.01 or not succeeded: self.cleanup_no_gain+=1
            else: self.cleanup_no_gain=0
        elif succeeded and gain is not None and gain>=self.settings.local_change_m2:
            # New exploration evidence allows cleanup of newly revealed edges.
            # Elapsed time alone still never resets a no-progress limit.
            self.cleanup_no_gain=0
        self.defer(candidate,now)
        return gain

    def select(self, data, resolution, origin, robot_xy, now):
        s=self.settings
        candidates,info=find_frontiers(data,resolution,origin,robot_xy,
            clearance=s.clearance,min_goal_distance=s.min_goal_distance,
            candidate_spacing=s.candidate_spacing)
        self.cooldowns=[v for v in self.cooldowns if v[2]>now]
        # Changed local evidence releases obsolete visit penalties; elapsed time
        # alone does not erase visits. Records still appear in the run events.
        self.visits=[v for v in self.visits if np.count_nonzero(
            local_evidence(data,resolution,origin,(v['x'],v['y'])) & ~v['evidence'])*.01 < s.local_change_m2]
        info.update(cooldown_filtered=0,low_gain_filtered=0,history_filtered=0)
        ranked=[]
        for c in candidates:
            if any(math.hypot(c.x-x,c.y-y)<s.visit_radius for x,y,t in self.cooldowns):
                info['cooldown_filtered']+=1; continue
            visits=[v for v in self.visits if math.hypot(c.x-v['x'],c.y-v['y'])<s.visit_radius]
            if sum(v['low_gain'] for v in visits)>=s.max_low_gain_visits:
                info['history_filtered']+=1; continue
            gain=visible_unknown_area(data,resolution,origin,(c.x,c.y),s.gain_radius)
            if gain<s.minimum_gain_m2:
                info['low_gain_filtered']+=1; continue
            score=gain/(1+.5*c.travel_distance)/(1+3*len(visits))
            ranked.append(replace(c,score=score,expected_gain_m2=gain))
        ranked.sort(key=lambda c:(-c.score,c.x,c.y))
        info['eligible_candidates']=len(ranked)
        terminal=info['clusters']==0
        opportunistic=(bool(ranked) and bool(self.visits) and
            ranked[0].travel_distance>=s.cleanup_departure_distance and
            self.cleanup_opportunistic_attempts<s.cleanup_opportunistic_limit)
        if info['robot_in_safe_free_space'] and (terminal or opportunistic):
            info['cleanup_attempts']=len(self.cleanup_attempts)
            info['cleanup_opportunistic_attempts']=self.cleanup_opportunistic_attempts
            info['cleanup_wall_travel_m']=self.cleanup_wall_travel_m
            if len(self.cleanup_attempts)>=s.cleanup_max_attempts:
                info['cleanup_stop_reason']='cleanup_attempt_limit'
            elif self.cleanup_no_gain>=s.cleanup_no_gain_limit:
                info['cleanup_stop_reason']='cleanup_no_progress_limit'
            else:
                cleanup,extra=find_cleanup_viewpoints(data,resolution,origin,robot_xy,
                    clearance=s.clearance,view_clearance=s.cleanup_view_clearance,
                    min_distance=s.min_goal_distance,wall_edges_only=not terminal)
                info.update(extra)
                # Each observation neighborhood gets at most one cleanup attempt.
                cleanup=[c for c in cleanup if all(math.hypot(c.x-x,c.y-y)>=.8
                                                   for x,y in self.cleanup_attempts)]
                original_count=len(cleanup)
                cleanup=[c for c in cleanup if self.cleanup_cost_reason(c) is None]
                info['cleanup_cost_filtered']=original_count-len(cleanup)
                info['cleanup_open_unknown_candidates']=sum(c.protects_open_unknown for c in cleanup)
                if terminal:
                    ranked=local_first(cleanup,s.cleanup_local_distance)
                    if not ranked and original_count:
                        info['cleanup_stop_reason']='cleanup_cost_limit'
                else:
                    on_route=on_route_cleanup(cleanup,ranked[0],data,resolution,origin,
                        clearance=s.clearance,local_distance=s.cleanup_local_distance,
                        max_detour=s.cleanup_max_route_detour)
                    ranked=[replace(c,opportunistic=True) for c in on_route]+ranked
                    info['cleanup_on_route_candidates']=len(on_route)
                info['eligible_candidates']=len(ranked)
        return ranked,info
