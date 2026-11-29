import json, sys
for p in sys.argv[1:]:
    r = [json.loads(l) for l in open(p)]
    a, b = r[0], r[-1]
    sim = b["received_sim_s"] - a["received_sim_s"]; mono = b["received_monotonic_s"] - a["received_monotonic_s"]
    print(p.split("/")[-1], "sim %.2f s, monotonic %.2f s, sim/monotonic %.4f" % (sim, mono, sim / mono))
    # per ~32 s window
    w = [x for x in r if x["edge"] == "odom->base_footprint"]
    for t0 in range(0, int(b["received_sim_s"]) - 30, 32):
        s = [x for x in w if t0 <= x["received_sim_s"] < t0 + 32]
        if len(s) > 2:
            ds = s[-1]["received_sim_s"] - s[0]["received_sim_s"]; dm = s[-1]["received_monotonic_s"] - s[0]["received_monotonic_s"]
            print("   sim %3d-%3d: ratio %.4f" % (t0, t0 + 32, ds / dm))
