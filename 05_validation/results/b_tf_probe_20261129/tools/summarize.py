import json, sys
from pathlib import Path
root = Path(sys.argv[1])
a = json.loads((root/"tf_analysis.json").read_text())[0]
print("observed", a.get("observed_duration"))
for e, v in a["edges"].items():
    print(e, "count", v["count"], "max gap", round(v["max_receipt_gap_wall_s"], 3), "gaps>0.2", len(v["gaps"]), "plateaus>0.5", len(v["unchanged_stamp_over_half_second"]), "age", {k: round(x, 3) for k, x in v["signed_age_s"].items()})
print("input max gaps", {k: (round(x, 3) if x else x) for k, x in a["input_max_gaps_wall_s"].items()})
print("image tf after 5s", a["image_tf_after_sim_5s"])
print("clock steps (B)", [(round(s["sim_s"], 2), round(s["discrepancy_s"], 3)) for s in a["clock_steps"]])
for g in a["map_gap_correlations"]:
    print(" gap sim %.2f wall %.3f cpu %s waits %s" % (g["start_sim_s"], g["gap_wall_s"], round(g.get("slam_cpu_percent_one_core", -1), 1), g.get("thread_wait_states")))
rows = [json.loads(l) for l in (root/"tf_default_bprobe_01_diagnostic/events.jsonl").read_text().splitlines() if l.strip()]
odom = [r for r in rows if r["kind"] == "tf" and r["edge"] == "odom->base_footprint"]
worst = max(zip(odom, odom[1:]), key=lambda p: p[1]["monotonic_s"] - p[0]["monotonic_s"])
print("largest odom gap at sim %.2f-%.2f" % (worst[0]["sim_s"], worst[1]["sim_s"]))
mission = [(a_, b_) for a_, b_ in zip(odom, odom[1:]) if a_["sim_s"] >= 4.0]
w2 = max(mission, key=lambda p: p[1]["monotonic_s"] - p[0]["monotonic_s"])
print("largest odom gap after sim 4.0: %.3f s at sim %.2f" % (w2[1]["monotonic_s"] - w2[0]["monotonic_s"], w2[0]["sim_s"]))
c = json.loads((root/"correlation.json").read_text())
print("nav results", [(n["at"], n["kind"], n["status"], n["error"]) for n in c["motion_results"] if n["kind"] == "nav"])
print("extrapolation", [(x["requested"], x["latest"], x["short_ms"]) for x in c["future_extrapolation_log_lines"]])
