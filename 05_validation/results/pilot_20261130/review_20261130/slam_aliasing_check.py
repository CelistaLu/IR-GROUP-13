"""Offline, read-only: is the place SLAM jumped to perceptually similar to where the robot really was?

On a consistent reference map (another run of the same scene), simulate a 360-ray scan from the
robot's true pose (odom pose re-expressed with the map->odom held just before the loop closures)
and from the pose SLAM believed after the jump (logged map pose). Compare the two scans in the
robot frame, and compare with control poses at the same distance in other directions.
Lidar: 360 rays, 20 m (tb3_rgb.sdf.xacro). No truth is used.
"""
import bisect, csv, glob, json, math, sys
from pathlib import Path
import numpy as np

W = Path(sys.argv[1]); REF = sys.argv[2]
LOG = W / "05_validation/results/pilot_20261130/runs"


def yaw(qz, qw):
    return 2 * math.atan2(qz, qw)


ref = W / "results" / REF
grid = np.load(ref / "final_map.npy"); meta = json.loads((ref / "final_map.json").read_bytes())
res = meta["resolution"]; q = meta["orientation"]; ox, oy, oth = (*meta["origin"], 2*math.atan2(q[2], q[3]))
occ = grid >= 65


def scan(pose, max_range=20.0, step=0.025):
    x, y, th = pose
    out = np.full(360, max_range)
    c0, s0 = math.cos(-oth), math.sin(-oth)
    for i in range(360):
        a = th + math.radians(i)
        for r in np.arange(0.1, max_range, step):
            px, py = x + r*math.cos(a) - ox, y + r*math.sin(a) - oy
            gx, gy = c0*px - s0*py, s0*px + c0*py
            col, row = int(gx // res), int(gy // res)
            if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
                break
            if occ[row, col]:
                out[i] = r
                break
    return out


def similarity(a, b):
    both = (a < 19.9) | (b < 19.9)
    return float(np.mean(np.abs(a[both] - b[both]) < 0.2)) if both.any() else 0.


def free(x, y):
    px, py = x - ox, y - oy
    c0, s0 = math.cos(-oth), math.sin(-oth)
    col, row = int((c0*px - s0*py) // res), int((s0*px + c0*py) // res)
    return 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1] and 0 <= grid[row, col] <= 20


for run, before_s, after_s in [tuple(a.split(":")) for a in sys.argv[3:]]:
    before_s, after_s = float(before_s), float(after_s)
    tr = [json.loads(l) for l in (W / "results" / run / "transitions.jsonl").read_text(encoding="utf-8").splitlines()]
    t0 = next(t["at"] for t in tr if t["event"] == "SYSTEM_READY")
    rows = [r for r in csv.DictReader(open(glob.glob(str(LOG / run / "b_telemetry/*/poses.csv"))[0])) if r["map_valid"] == "True"]
    st = [float(r["stamp"]) - t0 for r in rows]

    def at(t):
        r = rows[min(bisect.bisect_left(st, t), len(rows) - 1)]
        odom = (float(r["odom_x"]), float(r["odom_y"]), yaw(float(r["odom_qz"]), float(r["odom_qw"])))
        mp = (float(r["map_x"]), float(r["map_y"]), yaw(float(r["map_qz"]), float(r["map_qw"])))
        d = mp[2] - odom[2]; c, s = math.cos(d), math.sin(d)
        return odom, mp, (mp[0] - (c*odom[0] - s*odom[1]), mp[1] - (s*odom[0] + c*odom[1]), d)

    _, _, T_pre = at(before_s)
    odom, believed, _ = at(after_s)
    c, s = math.cos(T_pre[2]), math.sin(T_pre[2])
    true = (T_pre[0] + c*odom[0] - s*odom[1], T_pre[1] + s*odom[0] + c*odom[1], odom[2] + T_pre[2])
    shift = math.dist(true[:2], believed[:2]); turn = math.degrees(believed[2] - true[2])
    s_true = scan(true); s_bel = scan(believed)
    controls = []
    for k in range(16):
        a = 2*math.pi*k/16
        cx, cy = true[0] + shift*math.cos(a), true[1] + shift*math.sin(a)
        if free(cx, cy) and math.dist((cx, cy), believed[:2]) > 0.5:
            controls.append(similarity(s_true, scan((cx, cy, true[2] + math.radians(turn)))))
    print(f"{run}: true pose ({true[0]:+.2f},{true[1]:+.2f},{math.degrees(true[2]):+.0f}deg) vs believed "
          f"({believed[0]:+.2f},{believed[1]:+.2f},{math.degrees(believed[2]):+.0f}deg): shift {shift:.2f} m, turn {turn:+.1f} deg")
    print(f"   scan similarity true vs believed: {similarity(s_true, s_bel):.0%} of rays within 0.2 m")
    if controls:
        print(f"   controls (same shift, {len(controls)} other free directions): median {np.median(controls):.0%}, max {max(controls):.0%}")
