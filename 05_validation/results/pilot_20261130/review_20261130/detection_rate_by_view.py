"""Offline, read-only: per camera frame, which truth boards were in view, and did A's continuous
detector (via B's valid mapped observation at the same image stamp) report that class?

Only runs without a SLAM jump, so online map poses line up with truth. 'In view' = board centre
within +-25 deg of the optical axis, 0.8-3.0 m, front face towards the camera (incidence < 60 deg).
No occlusion test: a blocked board counts as a miss, so rates are lower bounds.
"""
import csv, glob, json, math, sys
from collections import defaultdict
from pathlib import Path

W = Path(sys.argv[1]); sys.path.insert(0, str(W / "03_src")); sys.path.insert(0, str(W / "05_validation/results/pilot_20261130"))
import offline_truth  # noqa: E402

LOG = W / "05_validation/results/pilot_20261130/runs"
RUNS = sys.argv[2:]
R_BINS = ((0.8, 1.2), (1.2, 1.6), (1.6, 2.0), (2.0, 2.5), (2.5, 3.0))
A_BINS = ((0, 10), (10, 20), (20, 30), (30, 60))
seen = defaultdict(int); hit = defaultdict(int)

for run in RUNS:
    res = W / "results" / run
    b = json.loads((LOG / run / "b_telemetry" / run / "metadata.json").read_bytes())["context"]
    boards = offline_truth.faces(LOG / run / "simulation" / b["world_file"], b)
    det = defaultdict(set)
    path = glob.glob(str(LOG / run / "b_telemetry" / "*" / "mapped_observations.csv"))[0]
    for r in csv.DictReader(open(path)):
        if r["valid"] == "True":
            det[round(float(r["image_stamp"]), 3)].add((r["class_label"], float(r["map_x"]), float(r["map_y"])))
    for line in (res / "telemetry.jsonl").read_text(encoding="utf-8").splitlines():
        f = json.loads(line)
        if f.get("event") != "camera_view_pose":
            continue
        x, y, yaw = f["robot_pose"]
        cx, cy = x + .064*math.cos(yaw) + .047*math.sin(yaw), y + .064*math.sin(yaw) - .047*math.cos(yaw)
        for board in boards:
            dx, dy = board.xy[0] - cx, board.xy[1] - cy
            rng = math.hypot(dx, dy)
            bearing = math.degrees(math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw)))
            incidence = math.degrees(math.acos(max(-1, min(1, -(dx*board.normal[0] + dy*board.normal[1]) / rng))))
            if not (0.8 <= rng < 3.0 and abs(bearing) <= 25 and incidence < 60):
                continue
            rb = next(i for i, (lo, hi) in enumerate(R_BINS) if lo <= rng < hi)
            ab = next(i for i, (lo, hi) in enumerate(A_BINS) if lo <= incidence < hi)
            seen[rb, ab] += 1
            got = det.get(round(f["image_stamp"], 3), set())
            if any(c == board.label and math.dist((mx, my), board.xy) < .5 for c, mx, my in got):
                hit[rb, ab] += 1

print("runs:", ", ".join(RUNS))
print("detected / frames with the board in view (range rows x incidence columns)")
print(" " * 14 + "".join(f"{f'{lo}-{hi} deg':>18}" for lo, hi in A_BINS))
for i, (lo, hi) in enumerate(R_BINS):
    cells = []
    for j in range(len(A_BINS)):
        n = seen[i, j]
        cells.append(f"{(f'{hit[i, j]}/{n} ({100*hit[i, j]/n:.0f}%)' if n else '-'):>18}")
    print(f"{f'{lo}-{hi} m':>12}  " + "".join(cells))
