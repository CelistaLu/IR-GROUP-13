"""Offline attribution: re-estimate the robot pose at each confirmation image time by fitting the recorded /scan to the
known simulated walls (world SDF), then move the registered sign position with that pose correction and re-score.

python3 -I laser_refit.py <world sdf.xacro> <results/run_id> <bag dir> <scoring dir> <out jsonl> [angle increment]

The optional last argument replaces the scan angle increment, e.g. 6.28/360 (sensitivity check only).
Needs ROS 2 Jazzy (rosbag2_py), numpy and scipy; run after `source /opt/ros/jazzy/setup.bash`.

Data only: the SDF is parsed as XML, nothing from the archive is executed.
"""
import glob, json, math, sys
import xml.etree.ElementTree as ET
from pathlib import Path

for p in glob.glob("/opt/ros/jazzy/lib/python3*/site-packages") + glob.glob("/opt/ros/jazzy/local/lib/python3*/dist-packages"):
    sys.path.insert(0, p)
import numpy as np
from scipy import ndimage, optimize
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message



def parse_inc(s):
    a, _, b = s.partition('/')
    return float(a) / float(b) if b else float(a)


sdf, run_dir, bag_dir, score_dir, out_path = sys.argv[1:6]
INC_OVERRIDE = parse_inc(sys.argv[6]) if len(sys.argv) > 6 else None   # sensitivity check only
run = Path(run_dir).name
ALIGN = np.array([-4.5, 0.0])          # world_from_map (loop / blocked), yaw 0
SCAN_Z = 0.15                          # base_link -> base_scan z (tf_static); base_footprint == base_link
SCAN_X = -0.064
RES = 0.01
X0, Y0, NX, NY = -7.0, -6.5, 1400, 1300


# ---------- world occupancy at laser height ----------
occ = np.zeros((NY, NX), dtype=bool)
gx, gy = np.meshgrid(X0 + (np.arange(NX) + 0.5) * RES, Y0 + (np.arange(NY) + 0.5) * RES)
world = ET.parse(sdf).getroot().find("world")
used = []
for m in world.findall("model"):
    if m.get("name") == "ground_plane":
        continue
    x, y, z, r, p, yaw = map(float, m.findtext("pose").split())
    for link in m.findall("link"):
        assert link.findtext("pose") is None
        for c in link.findall("collision"):
            assert c.findtext("pose") is None
            g = c.find("geometry")
            if g.find("box") is not None:
                lx, ly, lz = map(float, g.find("box").findtext("size").split())
                assert abs(r) < 1e-9 and abs(p) < 1e-9
                if not (z - lz / 2 <= SCAN_Z <= z + lz / 2):
                    continue
                hx, hy = lx / 2, ly / 2
            elif g.find("cylinder") is not None:
                rad = float(g.find("cylinder").findtext("radius")); ln = float(g.find("cylinder").findtext("length"))
                assert abs(abs(p) - math.pi / 2) < 1e-6 and abs(r) < 1e-9   # axis along model x
                dz = SCAN_Z - z
                if abs(dz) > rad:
                    continue
                hx, hy = ln / 2, math.sqrt(rad * rad - dz * dz)
            else:
                raise SystemExit(f"unknown geometry in {m.get('name')}")
            ca, sa = math.cos(yaw), math.sin(yaw)
            u = (gx - x) * ca + (gy - y) * sa
            v = -(gx - x) * sa + (gy - y) * ca
            occ |= (np.abs(u) <= hx) & (np.abs(v) <= hy)
            used.append(m.get("name"))
dist = (ndimage.distance_transform_edt(~occ) + ndimage.distance_transform_edt(occ)) * RES   # unsigned distance to the surface, both sides


def d_at(pts):
    ix = (pts[:, 0] - X0) / RES - 0.5
    iy = (pts[:, 1] - Y0) / RES - 0.5
    return ndimage.map_coordinates(dist, [iy, ix], order=1, mode="nearest")


# ---------- bag ----------
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
rd.set_filter(rosbag2_py.StorageFilter(topics=["/tf", "/scan"]))
scans, m2o, o2b = [], [], []


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


while rd.has_next():
    topic, data, _ = rd.read_next()
    msg = deserialize_message(data, get_message(types[topic]))
    if topic == "/scan":
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        scans.append((st, msg.angle_min, msg.angle_increment, np.asarray(msg.ranges, dtype=float), msg.range_min, msg.range_max))
        continue
    for tr in msg.transforms:
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        q = tr.transform
        row = (st, q.translation.x, q.translation.y, yaw_of(q.rotation))
        if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
            m2o.append(row)
        elif (tr.header.frame_id, tr.child_frame_id) == ("odom", "base_footprint"):
            o2b.append(row)
m2o = np.array(sorted(m2o)); o2b = np.array(sorted(o2b))
scan_t = np.array([s[0] for s in scans])


def interp(arr, t):
    i = np.searchsorted(arr[:, 0], t)
    i = min(max(i, 1), len(arr) - 1)
    a, b = arr[i - 1], arr[i]
    w = 0.0 if b[0] == a[0] else min(max((t - a[0]) / (b[0] - a[0]), 0.0), 1.0)
    dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    return a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw, min(abs(t - a[0]), abs(t - b[0]))


def compose(p, q):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (p[0] + c * q[0] - s * q[1], p[1] + s * q[0] + c * q[1], p[2] + q[2])


# ---------- registrations ----------
truth = {t["id"]: t for t in json.load(open(f"{score_dir}/truth_loop_face_centre.json"))}
ev = {t["target_id"]: t for t in json.load(open(f"{score_dir}/eval/{run}_tol025cm.json"))["targets"]}
recs = json.load(open(f"{run_dir}/targets.json", encoding="utf-8"))["records"]
obs = [json.loads(l) for l in open(f"{run_dir}/observations.jsonl", encoding="utf-8") if l.strip()]
out = open(out_path, "a")
for rec in recs:
    tid = rec["target_id"]
    e = ev[tid]
    tk = e["matched_truth_id"]
    if tk is None:   # nearest same-class truth for an unmatched registration
        w = np.array(e["world_position"])
        tk = min((k for k, v in truth.items() if v["class"] == rec["class_label"]), key=lambda k: np.linalg.norm(np.array(truth[k]["position"]) - w))
    tpos = np.array(truth[tk]["position"])
    stamps = [int(r.split("_")[0]) + int(r.split("_")[1].split(".")[0]) * 1e-9 for r in rec["image_refs"]]
    frame_pos = {}
    for o in obs:
        ob = o.get("observation") or {}
        if o.get("associated_id") == tid and ob.get("image_ref") in rec["image_refs"]:
            frame_pos[ob["image_ref"]] = ob["position"]
    sign_map = np.array([rec["x"], rec["y"], rec["z"]])
    sign_w = sign_map + np.array([ALIGN[0], ALIGN[1], 0.01])
    formal = float(np.linalg.norm(sign_w - tpos))
    per = []
    for ref, t in zip(rec["image_refs"], stamps):
        mo = interp(m2o, t); ob_ = interp(o2b, t)
        base = compose(mo[:3], ob_[:3])                       # map -> base_footprint
        sc = compose(base, (SCAN_X, 0.0, 0.0))                # map -> base_scan (planar)
        k = int(np.argmin(np.abs(scan_t - t))); st, amin, inc, rng, rmin, rmax = scans[k]
        ok = np.isfinite(rng) & (rng > max(rmin, 0.12)) & (rng < min(rmax, 12.0))
        ang = amin + (INC_OVERRIDE or inc) * np.arange(len(rng))
        pl = np.c_[rng[ok] * np.cos(ang[ok]), rng[ok] * np.sin(ang[ok])]
        c0, s0 = math.cos(sc[2]), math.sin(sc[2])
        pw = pl @ np.array([[c0, s0], [-s0, c0]]) + np.array([sc[0], sc[1]]) + ALIGN
        cen = np.array([sc[0], sc[1]]) + ALIGN

        def moved(x, P):
            c, s = math.cos(x[2]), math.sin(x[2])
            return (P - cen) @ np.array([[c, s], [-s, c]]) + cen + x[:2]

        before = d_at(pw)
        x = np.zeros(3)
        keep = np.ones(len(pw), bool)
        for it in range(3):
            res = optimize.least_squares(lambda x: d_at(moved(x, pw[keep])), x, loss="soft_l1", f_scale=0.03, x_scale=[0.05, 0.05, 0.02])
            x = res.x
            r_all = d_at(moved(x, pw))
            keep = r_all < max(0.10, 3 * np.median(r_all))
        J = res.jac
        ev_ = np.linalg.eigvalsh(J[:, :2].T @ J[:, :2])
        sw = moved(x, sign_w[None, :2])[0]
        corr = float(np.linalg.norm(np.r_[sw, sign_w[2]] - tpos))
        fp = frame_pos.get(ref)
        per.append(dict(ref=ref, t=t, scan_dt=abs(st - t), tf_gap=max(mo[3], ob_[3]), n=int(ok.sum()), kept=int(keep.sum()),
                        dx=float(x[0]), dy=float(x[1]), dyaw_deg=math.degrees(x[2]),
                        resid_before_med=float(np.median(before)), resid_after_med=float(np.median(d_at(moved(x, pw)))),
                        eig_min=float(ev_[0]), eig_max=float(ev_[1]), corrected_err=corr,
                        frame_pos=fp, robot_world=[float(cen[0]), float(cen[1])]))
    out.write(json.dumps(dict(run=run, target=tid, truth=tk, cls=rec["class_label"], formal_err=formal,
                              confirm_distance=rec.get("confirm_distance_m"), frames=per)) + "\n")
    last = per[-1]
    print(f"{run:<33}{tid:<14}{tk.replace('loop_sign_', ''):<12} formal {formal:.3f} -> refit {last['corrected_err']:.3f}"
          f"  corr ({last['dx']:+.3f},{last['dy']:+.3f},{last['dyaw_deg']:+.2f} deg)  resid {last['resid_before_med']:.3f}->{last['resid_after_med']:.3f}"
          f"  frames {[round(f['corrected_err'], 3) for f in per]}  eig_min {last['eig_min']:.0f}")
print("models at laser height:", len(used), file=sys.stderr)
