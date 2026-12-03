"""Offline, read-only: split each registration of one run into its observations and undo the SLAM jump.

For every observation: map position as logged; the map->odom correction at its image stamp; the
position re-expressed with the map->odom that held just before the jump (p_pre = T_pre * T_t^-1 * p);
viewing range/angles from the robot's odom pose re-expressed the same way. Truth is used only here.
"""
import bisect, csv, glob, json, math, sys
from pathlib import Path

W = Path(sys.argv[1]); run = sys.argv[2]; jump_t = float(sys.argv[3])  # mission seconds
res = W / "results" / run
logs = W / "05_validation/results/pilot_20261130/runs" / run


def jl(p):
    return [json.loads(l) for l in p.read_text(encoding="utf-8").splitlines() if l.strip()]


def yaw(qz, qw):
    return 2 * math.atan2(qz, qw)


tr = jl(res / "transitions.jsonl")
t0 = next(t["at"] for t in tr if t["event"] == "SYSTEM_READY")
sig = json.loads((W / "06_experiments/mission_integration_20261124/members/sheng_lin/simulation/config/underground_loop_signs.json").read_text(encoding="utf-8-sig"))
truth = {s["id"]: ((s["position"][0] + 4.5, s["position"][1]), s["yaw"]) for s in sig}  # map = world - spawn(-4.5, 0, yaw 0)

# map->odom series from B's pose samples.
poses = [r for r in csv.DictReader((glob.glob(str(logs / "b_telemetry/*/poses.csv"))[0] and open(glob.glob(str(logs / "b_telemetry/*/poses.csv"))[0])))
         if r["map_valid"] == "True"]
series = []
for r in poses:
    ox, oy, oth = float(r["odom_x"]), float(r["odom_y"]), yaw(float(r["odom_qz"]), float(r["odom_qw"]))
    mx, my, mth = float(r["map_x"]), float(r["map_y"]), yaw(float(r["map_qz"]), float(r["map_qw"]))
    d = math.atan2(math.sin(mth - oth), math.cos(mth - oth)); c, s = math.cos(d), math.sin(d)
    series.append((float(r["stamp"]), (mx - (c*ox - s*oy), my - (s*ox + c*oy), d), (ox, oy, oth)))
stamps = [s[0] for s in series]


def at(stamp):
    i = min(max(bisect.bisect_left(stamps, stamp), 0), len(series) - 1)
    if i and abs(stamps[i-1] - stamp) < abs(stamps[i] - stamp):
        i -= 1
    return series[i]


pre = at(t0 + jump_t - 0.5)[1]


def apply(T, p):
    c, s = math.cos(T[2]), math.sin(T[2])
    return (T[0] + c*p[0] - s*p[1], T[1] + s*p[0] + c*p[1])


def inverse(T):
    c, s = math.cos(T[2]), math.sin(T[2])
    return (-(c*T[0] + s*T[1]), -(-s*T[0] + c*T[1]), -T[2])


obs = jl(res / "observations.jsonl")
starts = [r for r in jl(res / "nav_goals.jsonl") if r["event"] == "confirmation_started"]
targets = json.loads((res / "targets.json").read_text(encoding="utf-8"))
records = targets["records"] if isinstance(targets, dict) else targets
print(f"run {run}; jump at mission {jump_t:.1f} s; map->odom before jump = ({pre[0]:+.2f}, {pre[1]:+.2f}, {math.degrees(pre[2]):+.1f} deg)")
for rec in sorted(records, key=lambda r: r["first_confirmed_at"]):
    start = [s for s in starts if s["target_id"] == rec["target_id"] and s["at"] <= rec["first_confirmed_at"]][-1]
    rows = [o for o in obs if o["confirmation_token"] == start["token"]]
    print(f"\n{rec['target_id']} ({rec['class_label']}) registered at mission {rec['first_confirmed_at']-t0:.1f} s, logged ({rec['x']:.2f}, {rec['y']:.2f})")
    for o in rows:
        ob = o["observation"]; stamp = ob["stamp_ns"] / 1e9
        stamp_t, T, odom = at(stamp)
        p = ob["position"][:2]
        p_pre = apply(pre, apply(inverse(T), p))
        robot_pre = apply(pre, odom[:2]); robot_yaw_pre = odom[2] + pre[2]
        best = min(((math.dist(p_pre, xy), k) for k, (xy, _) in truth.items() if rec["class_label"].lower() in k))
        k = best[1]; (tx, ty), tyaw = truth[k]
        cam = (robot_pre[0] + .064*math.cos(robot_yaw_pre) + .047*math.sin(robot_yaw_pre),
               robot_pre[1] + .064*math.sin(robot_yaw_pre) - .047*math.cos(robot_yaw_pre))
        rng = math.dist(cam, (tx, ty))
        ray = math.atan2(ty - cam[1], tx - cam[0])
        incidence = math.degrees(math.acos(max(-1, min(1, -(math.cos(ray)*math.cos(tyaw) + math.sin(ray)*math.sin(tyaw))))))
        bearing = math.degrees(math.atan2(math.sin(ray - robot_yaw_pre), math.cos(ray - robot_yaw_pre)))
        print(f"  img {stamp-t0:6.1f} s | logged ({p[0]:+.2f},{p[1]:+.2f}) err vs {k} {math.dist(p,(tx,ty)):.2f} m"
              f" | map->odom ({T[0]:+.2f},{T[1]:+.2f},{math.degrees(T[2]):+.1f}deg)"
              f" | pre-jump frame ({p_pre[0]:+.2f},{p_pre[1]:+.2f}) err {best[0]:.2f} m"
              f" | camera->sign {rng:.2f} m, off-axis {bearing:+.1f} deg, incidence {incidence:.1f} deg")
