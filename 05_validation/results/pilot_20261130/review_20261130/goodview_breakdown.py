"""Offline, read-only: why does one run score 0 good views? Re-run the same check with parts removed.

Variants per run: full check (final map LOS + online map poses), geometry only (no map at all),
and the full check restricted to frames before a given mission time. Also compares two final maps.
"""
import json, math, sys
from dataclasses import fields
from pathlib import Path
import numpy as np

W = Path(sys.argv[1]); sys.path.insert(0, str(W / "03_src"))
sys.path.insert(0, str(W / "05_validation/results/pilot_20261130"))
from frontiers.wall_view import WallSettings, point_visible, _camera, _in_view  # noqa: E402
import offline_truth  # noqa: E402

LOG = W / "05_validation/results/pilot_20261130/runs"


def load(run):
    res = W / "results" / run
    summary = json.loads((res / "summary.json").read_bytes())
    b = json.loads((LOG / run / "b_telemetry" / run / "metadata.json").read_bytes())["context"]
    boards = offline_truth.faces(LOG / run / "simulation" / b["world_file"], b)
    grid = np.load(res / "final_map.npy"); meta = json.loads((res / "final_map.json").read_bytes())
    q = meta["orientation"]; origin = (*meta["origin"], 2*math.atan2(q[2], q[3]))
    params = json.loads((res / "run_context.json").read_bytes())["parameters"]
    s = WallSettings(**{f.name: params[f"wall.{f.name}"] for f in fields(WallSettings) if f.name not in ("cam_x", "cam_y")},
                     cam_x=params["camera.forward_m"], cam_y=params["camera.left_m"])
    frames = [json.loads(l) for l in (res / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()]
    frames = [f for f in frames if f.get("event") == "camera_view_pose"
              and summary["start_sim_time"] <= f["image_stamp"] <= summary["end_sim_time"]]
    return summary, boards, grid, meta["resolution"], origin, s, frames


for run, cut in ((sys.argv[2], float(sys.argv[3])), (sys.argv[4], None)):
    summary, boards, grid, res, origin, s, frames = load(run)
    t0 = summary["start_sim_time"]
    full, geom, early = set(), set(), set()
    for f in frames:
        for b in boards:
            cx, cy, co, si = _camera(f["robot_pose"], s)
            if _in_view(b.xy[0]-cx, b.xy[1]-cy, *b.normal, co, si, s):
                geom.add(b.board_id)
            if point_visible(grid, res, origin, f["robot_pose"], b.xy, b.normal, s):
                full.add(b.board_id)
                if cut is not None and f["image_stamp"] - t0 < cut:
                    early.add(b.board_id)
    line = f"{run}: frames {len(frames)} | full check {len(full)}/{len(boards)} | geometry only (no map) {len(geom)}/{len(boards)}"
    if cut is not None:
        line += f" | full check, frames before {cut:.0f} s: {len(early)}/{len(boards)}"
    print(line)

# Final-map agreement: occupied cells of run A within 0.1 m of an occupied cell of run B (same map frame).
def occupied(run):
    _, _, grid, res, origin, _, _ = load(run)
    r, c = np.nonzero(grid >= 65)
    co, si = math.cos(origin[2]), math.sin(origin[2])
    x, y = (c + .5) * res, (r + .5) * res
    return np.stack((origin[0] + co*x - si*y, origin[1] + si*x + co*y), axis=1)

from scipy.spatial import cKDTree  # noqa: E402
ref = occupied(sys.argv[4]); tree = cKDTree(ref)
for run in sys.argv[2:3] + sys.argv[5:]:
    pts = occupied(run)
    d, _ = tree.query(pts)
    print(f"final map {run} vs {sys.argv[4]}: occupied cells within 0.10 m {np.mean(d <= .10):.0%}, within 0.25 m {np.mean(d <= .25):.0%} (n={len(pts)})")
