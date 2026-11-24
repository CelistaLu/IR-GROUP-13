"""Additional offline diagnostics for the blocked-layout headless test."""
import json
import math
from pathlib import Path
import sys
import numpy as np

c = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(c / '03_src/frontiers'))
from evaluate_layout import scene_rectangles, raster_reference
from frontier_core import reachable_geometry, world_to_grid, grid_to_world
folder = c / '05_validation/results' / sys.argv[1]
run = json.loads((folder / 'exploration/run.json').read_text())
grid = np.load(folder / 'exploration/final_map.npy')
meta = json.loads((folder / 'exploration/final_map.json').read_text())
scene = folder / 'inputs/underground_blocked.sdf.xacro'
rectangles, _ = scene_rectangles(scene)
x, y, wall, inside, safe, _ = raster_reference(rectangles, (-4.5, 0))
q = meta['orientation']
yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
dx, dy = x+4.5-meta['origin'][0], y-meta['origin'][1]
cols = np.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/meta['resolution']).astype(int)
rows = np.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/meta['resolution']).astype(int)
valid = (rows>=0)&(cols>=0)&(rows<grid.shape[0])&(cols<grid.shape[1])
seen = np.full(x.shape, -1)
seen[valid] = grid[rows[valid], cols[valid]]
known = seen >= 0
occupied_rows, occupied_cols = np.where(grid >= 65)
local_x, local_y = (occupied_cols+.5)*meta['resolution'], (occupied_rows+.5)*meta['resolution']
points = np.column_stack((meta['origin'][0]+math.cos(yaw)*local_x-math.sin(yaw)*local_y-4.5,
                          meta['origin'][1]+math.sin(yaw)*local_x+math.cos(yaw)*local_y))
nearest = np.full(len(points), np.inf)
for cx, cy, sx, sy, angle in rectangles:
    dx, dy = points[:,0]-cx, points[:,1]-cy
    lx, ly = math.cos(angle)*dx+math.sin(angle)*dy, -math.sin(angle)*dx+math.cos(angle)*dy
    qx, qy = abs(lx)-sx/2, abs(ly)-sy/2
    signed = np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0)
    nearest = np.minimum(nearest, abs(signed))
log = (folder / 'scene.log').read_text(errors='replace')
active_log = log.rsplit('Managed nodes are active', 1)[-1]
velocities = json.loads((folder / 'stopped_velocity.json').read_text())
events = run['events']
results = [e for e in events if e['event'] == 'goal_result']
summary = dict(
    reachable_center_free_fraction=float(((seen>=0)&(seen<=20))[safe].mean()),
    reachable_center_occupied_fraction=float((seen>=65)[safe].mean()),
    observed_occupied_to_collision_surface_median_m=float(np.median(nearest)),
    observed_occupied_to_collision_surface_p95_m=float(np.percentile(nearest,95)),
    observed_occupied_cells=len(points),
    surface_metric_limit='One-sided observed occupied cells to planar static collision footprints, including signs and pipes; not unseen-region accuracy.',
    initial_known_area_m2=run['samples'][0]['known_area_m2'],
    final_known_area_m2=float((grid>=0).sum()*meta['resolution']**2),
    goal_failures=[e for e in results if e['status'] != 4 or e['error'] != 0],
    goal_successes=sum(e['status']==4 and e['error']==0 for e in results),
    goals_sent=sum(e['event']=='goal_sent' for e in events),
    navigation_tf_exception_lines=active_log.count('Exception in transformPose'),
    startup_tf_extrapolation_lines=log.rsplit('Managed nodes are active', 1)[0].count('extrapolation'),
    world_to_map_error_lines=active_log.count('worldToMap failed'),
    failed_progress_lines=active_log.count('Failed to make progress'),
    zero_speed_sample_count=len(velocities),
    stopped_max_abs_linear=max((abs(v['linear']) for v in velocities), default=None),
    stopped_max_abs_angular=max((abs(v['angular']) for v in velocities), default=None),
    inputs_unchanged=json.loads((folder/'process_status.json').read_text())['inputs_unchanged'],
)
last = run['samples'][-1]
origin = (*meta['origin'], yaw)
free, clearance, distances = reachable_geometry(grid, meta['resolution'], origin, (last['x'], last['y']), .23)
col, row = world_to_grid(last['x'], last['y'], meta['resolution'], origin)
summary['last_sample_replay'] = dict(
    note='Last logged pose with final saved map; not an exact synchronized snapshot of the termination check.',
    map_xy=[last['x'],last['y']], world_xy=[last['x']-4.5,last['y']],
    grid_value=int(grid[row,col]), online_clearance_m=float(clearance[row,col]),
    connected_safe_cells=int((distances>=0).sum()),
    final_frontier_diagnostics=run.get('final_frontier_diagnostics'))
safe_rows, safe_cols = np.where(free & (clearance >= .23))
wx, wy = grid_to_world(safe_cols,safe_rows,meta['resolution'],origin)
summary['last_sample_replay']['nearest_safe_cell_distance_m'] = float(np.hypot(wx-last['x'],wy-last['y']).min())
(folder / 'diagnostics.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
