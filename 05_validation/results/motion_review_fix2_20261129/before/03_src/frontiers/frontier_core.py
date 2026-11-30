"""Frontier extraction from online occupancy grids; no scene/target truth inputs."""
from dataclasses import dataclass
from collections import deque
import math
import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class Candidate:
    x: float
    y: float
    yaw: float
    frontier_cells: int
    travel_distance: float
    score: float
    expected_gain_m2: float = 0.0
    kind: str = 'frontier'
    opportunistic: bool = False
    protects_open_unknown: bool = False


def grid_to_world(col, row, resolution, origin):
    x, y = (col + .5) * resolution, (row + .5) * resolution
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return origin[0] + c*x - s*y, origin[1] + s*x + c*y


def world_to_grid(x, y, resolution, origin):
    dx, dy = x-origin[0], y-origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return math.floor((c*dx+s*dy)/resolution), math.floor((-s*dx+c*dy)/resolution)


def reachable_geometry(data, resolution, origin, robot_xy, clearance):
    """Common known-free footprint test and four-connected travel distances."""
    free = (data >= 0) & (data <= 20)
    obstacle_free = ~((data >= 65) | ((data > 20) & (data < 65)))
    clearance_m = ndimage.distance_transform_edt(np.pad(obstacle_free, 1))[1:-1, 1:-1] * resolution
    safe = free & (clearance_m >= clearance)
    col, row = world_to_grid(*robot_xy, resolution, origin)
    height, width = data.shape
    distances = np.full(data.shape, -1, dtype=int)
    if not (0 <= row < height and 0 <= col < width and safe[row, col]):
        return free, clearance_m, distances
    distances[row, col] = 0
    queue = deque([(row, col)])
    while queue:
        r, c = queue.popleft()
        for rr, cc in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
            if 0 <= rr < height and 0 <= cc < width and safe[rr, cc] and distances[rr, cc] < 0:
                distances[rr, cc] = distances[r,c]+1
                queue.append((rr,cc))
    return free, clearance_m, distances


def find_frontiers(data, resolution, origin, robot_xy, *, clearance=.23,
                   min_cluster=3, backoff=.35, min_goal_distance=.65,
                   candidate_spacing=.65, max_candidates_per_cluster=12):
    """Return ranked approach points and diagnostics.

    Free=0..20, occupied>=65, other values are non-traversable. Unknown=-1.
    Frontier cells are free cells four-adjacent to unknown; outside the grid
    is not treated as observed unknown. Goals are backed off onto connected,
    obstacle-inflated free space. Nav2 must still validate the actual path.
    """
    data = np.asarray(data)
    if (data.ndim != 2 or resolution <= 0 or clearance < 0 or min_cluster < 1 or backoff <= 0
            or min_goal_distance < 0 or candidate_spacing <= 0 or max_candidates_per_cluster < 1):
        raise ValueError('Invalid grid or extraction parameters')
    free, clearance_m, distances = reachable_geometry(data,resolution,origin,robot_xy,clearance)
    unknown = data == -1
    cross = ndimage.generate_binary_structure(2, 1)
    frontier = free & ndimage.binary_dilation(unknown, structure=cross)
    info = {'raw_frontier_cells': int(frontier.sum()), 'clusters': 0,
            'reachable_candidates': 0, 'robot_in_safe_free_space': False}
    if not (distances>=0).any():
        return [], info
    info['robot_in_safe_free_space'] = True
    # Wall-adjacent unknown slivers are not useful openings. Splitting at
    # inflated obstacles prevents one giant perimeter cluster from repeatedly
    # choosing a nearby wall instead of a genuine unexplored passage.
    navigable_frontier = frontier & (clearance_m >= clearance)
    info['safe_frontier_cells'] = int(navigable_frontier.sum())
    labels, count = ndimage.label(navigable_frontier, structure=np.ones((3,3)))
    candidates = []
    rr_grid, cc_grid = np.indices(data.shape)
    # Apply the distance constraint BEFORE choosing representatives, so a nearby
    # representative cannot hide more useful points in the same frontier.
    wx, wy = grid_to_world(cc_grid, rr_grid, resolution, origin)
    distant = np.hypot(wx-robot_xy[0], wy-robot_xy[1]) >= min_goal_distance
    for label in range(1, count+1):
        cluster = labels == label
        size = int(cluster.sum())
        if size < min_cluster:
            continue
        info['clusters'] += 1
        distance_to_cluster = ndimage.distance_transform_edt(~cluster) * resolution
        choices = (distances >= 0) & distant & (distance_to_cluster <= backoff + resolution)
        if not choices.any():
            continue
        # Prefer the requested standoff, then shortest known-space route.
        cost = np.abs(distance_to_cluster - backoff) + distances * resolution * .03
        cost[~choices] = np.inf
        frontier_points = np.argwhere(cluster)
        for _ in range(max_candidates_per_cluster):
            if not np.isfinite(cost).any(): break
            r, c = np.unravel_index(np.argmin(cost), data.shape)
            x, y = grid_to_world(c, r, resolution, origin)
            # Face the local boundary, not the centroid of a wrapping cluster.
            cr, cc = frontier_points[np.argmin(((frontier_points-[r,c])**2).sum(axis=1))]
            fx, fy = grid_to_world(cc, cr, resolution, origin)
            travel = float(distances[r,c]*resolution)
            candidates.append(Candidate(x,y,math.atan2(fy-y,fx-x),size,travel,
                                        size*resolution/(1+travel)))
            cost[np.hypot(rr_grid-r, cc_grid-c)*resolution < candidate_spacing] = np.inf
    candidates.sort(key=lambda c: (-c.score,c.x,c.y))
    info['reachable_candidates'] = len(candidates)
    return candidates, info
