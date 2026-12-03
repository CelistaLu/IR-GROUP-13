"""Read archived navigation/TICK logs and print the tables used for the pilot threshold."""
import json
from collections import defaultdict
from dataclasses import dataclass, field
from math import isfinite
from pathlib import Path
from statistics import median, quantiles


RESULTS = Path(__file__).resolve().parents[3] / "results"
PREFIXES = ("motionfix_", "motionfix2_", "cp_")
THRESHOLDS = (0.12, 0.25, 0.5, 1.0)


@dataclass
class Samples:
    values: list[float] = field(default_factory=list)
    missing: int = 0
    mismatched: int = 0


def records(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def collect(run):
    sent = {r["token"]: r["goal"] for r in records(run / "nav_goals.jsonl")
            if r.get("kind") == "nav" and r["event"] == "sent"
            and r["goal"]["data"]["kind"] == "frontier"}
    ticks = iter(r for r in records(run / "events.jsonl") if r["kind"] == "TICK")
    segments = {}
    active = None
    started = None
    for tr in records(run / "transitions.jsonl"):
        for action in tr["actions"]:
            if action["kind"] == "SEND_NAV":
                active = action["token"]
                started = tr["at"]
                if active in sent:
                    assert sent[active] == action["data"]["goal"]
                    segments[active] = Samples()
        if tr["event"] != "TICK":
            continue
        tick = next(ticks)
        assert tick["at"] == tr["at"], "events and transitions must pair in dispatch order"
        if (active not in segments or tr["old_phase"] != "NAVIGATING"
                or tr["new_phase"] != "NAVIGATING" or tr["reason"] == "suppressed_by_higher_priority"
                or tr["at"] - started < 5):
            continue
        samples = segments[active]
        data = tick["data"]
        value = data["current_gain_m2"]
        if value is None or not isfinite(value) or value < 0:
            samples.missing += 1
        elif ("wall_gain_nav_token" in data
              and (data["wall_gain_nav_token"] != active
                   or data["wall_gain_goal_id"] != sent[active]["goal_id"])):
            samples.mismatched += 1
        else:
            samples.values.append(value)
    assert next(ticks, None) is None and segments.keys() == sent.keys()
    return list(segments.values())


def report(name, segments):
    values = [value for segment in segments for value in segment.values]
    minima = [min(segment.values) for segment in segments if segment.values]
    q1, _, q3 = quantiles(values, n=4, method="inclusive")
    p = (min(values), q1, median(values), q3, max(values))
    hits = [sum(low < threshold for low in minima) for threshold in THRESHOLDS]
    print(name, len(segments), len(minima),
          len(values), *(f"{v:.3f}" for v in p), *hits, sep=" | ")
    if any(s.missing or s.mismatched for s in segments):
        print("Excluded missing/invalid or mismatched samples:",
              sum(s.missing for s in segments), sum(s.mismatched for s in segments))


if __name__ == "__main__":
    groups = defaultdict(list)
    print("run | frontier | sampled segments after 5s | ticks | min | Q1 | median | Q3 | max"
          " | V<0.12 | V<0.25 | V<0.5 | V<1.0")
    for prefix in PREFIXES:
        for run in sorted(RESULTS.glob(prefix + "*")):
            if run.is_dir():
                segments = collect(run)
                report(run.name, segments)
                groups[prefix].extend(segments)
    report("motionfix_ + motionfix2_", groups["motionfix_"] + groups["motionfix2_"])
    report("cp_*", groups["cp_"])
