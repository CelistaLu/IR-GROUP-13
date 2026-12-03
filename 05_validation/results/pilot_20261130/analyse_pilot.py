"""Offline, observation-only metrics for the continuous-detector pilot."""
import argparse
from collections import Counter, defaultdict, deque
import csv
import json
import math
from pathlib import Path
import re
import sys


BATCH = Path(__file__).resolve().parent
WORKSPACE = BATCH.parents[2]
sys.path.insert(0, str(WORKSPACE / "03_src"))
from mission_control.sign_motion import SignAttempts


def json_file(path):
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def json_lines(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def distances(values):
    ordered = sorted(values)
    if not ordered:
        return {"count": 0}
    def quantile(fraction):
        point = fraction * (len(ordered) - 1)
        lo, hi = math.floor(point), math.ceil(point)
        return round(ordered[lo] + (ordered[hi] - ordered[lo]) * (point - lo), 4)
    return dict(count=len(ordered), min=quantile(0), q1=quantile(.25), median=quantile(.5),
                q3=quantile(.75), max=quantile(1))


def separation(pose, goal):
    if pose is None or goal is None:
        return None
    return math.hypot(pose[0] - goal["data"]["x"], pose[1] - goal["data"]["y"])


def mission_events(events, transitions, params):
    # Core sorts each batch by priority, stably within a kind. Align receipts
    # by time and kind; pairing the two JSONL streams by row would be wrong.
    queue = defaultdict(deque)
    for event in events:
        queue[event["at"], event["kind"]].append(event)
    active = None
    threshold = params.get("proposed.threshold_m2", .25)
    guard = params.get("proposed.min_goal_distance_m", 2.)
    hold = params.get("core.minimum_hold_s", 5.)
    cap = params.get("proposed.max_switches", 3)
    profiles = defaultdict(list)
    first_low = {}
    near_eligible_ticks = near_policy_holds = near_policy_low_holds = switches = 0
    trigger_reasons = Counter()
    arrivals, decision_distances, applied_distances = {}, {}, {}
    switched_id = None
    segments = {}
    success_count = 0
    attempts = SignAttempts(radius=params.get("association_radius_m", .5),
                            max_attempts=params.get("sign.max_attempts", 4))
    attempt_groups = {}
    last_attempt = None
    pending = {}
    request_pose = None
    ticks_without_pose = 0
    for tr in transitions:
        at, kind, reason = tr["at"], tr["event"], tr["reason"]
        event = queue[at, kind].popleft()
        data = event["data"]
        if kind == "REGISTRATION_RESULT" and event["token"] in pending:
            entry = pending.pop(event["token"])
            if data["accepted"]:
                attempts.registered(entry)
                attempt_groups[entry.key]["registered"] = True
        if kind == "TICK":
            request_pose = data.get("robot_pose")
        if reason in ("candidate_waiting_for_cancel", "revisit_waiting_for_stop"):
            trigger_reasons[reason] += 1
        if reason == "confirmation_succeeded":
            success_count += 1
        if reason == "navigation_arrived" and event["token"] in segments:
            arrivals.setdefault(segments[event["token"]]["goal"]["goal_id"], []).append(at)
        if reason == "strategy_requested_switch" and active is not None:
            decision_distances[active] = separation(data.get("robot_pose"), segments[active]["goal"])
        if reason == "strategy_switch_applied":
            switches += 1
            if active is not None:
                # All events in a dispatch batch carry its time, even if the TICK
                # is handled after CANCEL_ACK. Use only that batch's actual pose.
                ticks = queue.get((at, "TICK"))
                robot = ticks[0]["data"].get("robot_pose") if ticks else None
                applied_distances[active] = separation(robot, segments[active]["goal"])
        if (active is not None and kind == "TICK" and tr["old_phase"] == "NAVIGATING"
                and reason not in ("suppressed_by_higher_priority", "terminal_ignored")):
            seg = segments[active]
            goal = seg["goal"]
            gain = data.get("current_gain_m2")
            if (reason == "strategy_hold" and goal["data"]["kind"] == "frontier"
                    and goal["goal_id"] != switched_id and switches < cap):
                d = separation(request_pose, goal)
                if d is not None and d < guard:
                    # ProposedStrategy tests this guard before examining the result
                    # or gain. Record actual policy calls separately from 5 Hz ticks.
                    near_policy_holds += 1
                    if (isinstance(gain, (int, float)) and 0 <= gain < threshold
                            and data.get("wall_gain_nav_token") == active
                            and data.get("wall_gain_goal_id") == goal["goal_id"]):
                        near_policy_low_holds += 1
            if (goal["data"]["kind"] == "frontier" and data.get("wall_gain_goal_id") == goal["goal_id"]
                    and data.get("wall_gain_nav_token") == active and isinstance(gain, (int, float))
                    and math.isfinite(gain) and 0 <= gain < threshold):
                d = separation(request_pose, goal)
                if d is None or not math.isfinite(d):
                    ticks_without_pose += 1
                else:
                    profiles["all_low_ticks"].append(d)
                    if at - seg["start"] >= hold:
                        profiles["after_hold_low_ticks"].append(d)
                        first_low.setdefault(active, d)
                        if (d < guard and tr["new_phase"] == "NAVIGATING" and
                                goal["goal_id"] != switched_id and switches < cap):
                            near_eligible_ticks += 1
        for action in tr["actions"]:
            detail = action["data"]
            if action["kind"] == "SEND_NAV":
                active = action["token"]
                segments[active] = {"start": at, "goal": detail["goal"]}
                if reason == "strategy_switch_applied":
                    switched_id = detail["goal"]["goal_id"]
            elif action["kind"] == "START_CONFIRM":
                last_attempt = attempts.start(detail["class_label"], detail["position"], None, at)
                if last_attempt.attempts != detail["attempt"]:
                    raise ValueError(f"Attempt replay differs from core at {at}, token {action['token']}")
                group = attempt_groups.setdefault(last_attempt.key, {
                    "class_label": detail["class_label"], "registered": False, "attempts": []})
                group["attempts"].append(dict(at=at, slot=detail["target_id"], position=detail["position"],
                                              attempt=detail["attempt"], mode=detail["mode"]))
            elif action["kind"] == "SUBMIT_REGISTRATION":
                pending[action["token"]] = last_attempt
    for group in attempt_groups.values():
        group["count"] = len(group["attempts"])
        group["at_limit"] = group["count"] >= attempts.max_attempts
    profiles["first_low_after_hold_per_segment"] = list(first_low.values())
    distance_report = {"threshold_m2": threshold, "guard_m": guard, "minimum_hold_s": hold,
                       "otherwise_eligible_low_near_ticks": near_eligible_ticks,
                       "strategy_hold_calls_inside_guard": near_policy_holds,
                       "low_gain_strategy_hold_calls_inside_guard": near_policy_low_holds,
                       "low_ticks_without_valid_pose": ticks_without_pose,
                       "ordinary_navigation_segments": sum(s["goal"]["data"]["kind"] == "frontier" for s in segments.values())}
    for name in ("all_low_ticks", "after_hold_low_ticks", "first_low_after_hold_per_segment"):
        values = profiles[name]
        distance_report[name] = dict(**distances(values), below_guard=sum(d < guard for d in values),
                                     at_or_beyond_guard=sum(d >= guard for d in values))
    confirmations = dict(triggered=sum(trigger_reasons.values()), triggers_by_reason=dict(trigger_reasons),
                         started=sum(g["count"] for g in attempt_groups.values()), succeeded=success_count,
                         confirmed_by_attempt_entry=attempt_groups)
    return distance_report, confirmations, arrivals, decision_distances, applied_distances


def perception(logs, run):
    pattern = re.compile(r"Published ([A-Za-z0-9_-]+): .*?(\d+_\d{9}\.png)")
    published, frames, publisher_messages = Counter(), Counter(), Counter()
    detector_logs = sorted(logs.glob("detector*.log"))
    for path in detector_logs:
        for cls, frame in pattern.findall(path.read_text(encoding="utf-8", errors="replace")):
            published[cls] += 1
            frames[frame] += 1
            publisher_messages[cls, frame] += 1
    telemetry = logs / "b_telemetry" / run
    mapped, invalid, ids, mapped_by_class, mapped_messages = Counter(), Counter(), Counter(), Counter(), Counter()
    observations = telemetry / "mapped_observations.csv"
    if observations.is_file():
        with observations.open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                mapped_by_class[row["class_label"]] += 1
                mapped_messages[row["class_label"], Path(row["image_ref"]).name] += 1
                ids["empty" if row["target_id"] == "" else "nonempty"] += 1
                valid = row["valid"].lower() == "true"
                mapped["valid" if valid else "invalid"] += 1
                if not valid:
                    invalid[row["invalid_reason"]] += 1
    images = [f for f in (logs / "images").rglob("*") if f.is_file()]
    return dict(publisher_log_files=[p.name for p in detector_logs], published=sum(published.values()),
                published_by_class=dict(published), source_frames=len(frames), multi_sign_frames=sum(n>1 for n in frames.values()),
                publications_per_frame_histogram=dict(Counter(frames.values())), images_files=len(images),
                images_bytes=sum(f.stat().st_size for f in images), mapped_csv_present=observations.is_file(),
                mapped_valid=mapped["valid"], mapped_invalid=mapped["invalid"], invalid_by_reason=dict(invalid),
                mapped_by_class=dict(mapped_by_class), mapped_id_counts=dict(ids),
                publications_also_in_mapped_csv=sum((publisher_messages & mapped_messages).values()),
                published_without_mapped_record=sum((publisher_messages - mapped_messages).values()),
                mapped_without_published_log=sum((mapped_messages - publisher_messages).values()),
                b_run_context_class_only=json_file(telemetry / "metadata.json").get("context", {}).get("allow_class_only_detections"))


def analyse(run, log_root):
    logs = log_root / run
    result = WORKSPACE / "results" / run
    summary = json_file(result / "summary.json")
    context = json_file(result / "run_context.json")
    events = json_lines(result / "events.jsonl")
    transitions = json_lines(result / "transitions.jsonl")
    adapter = json_lines(result / "adapter.jsonl")
    ops = json_lines(result / "nav_goals.jsonl")
    dist, confirm, arrivals, requested, applied = mission_events(events, transitions, context.get("parameters", {}))
    launch_file = logs / "launch.log"
    launch = launch_file.read_text(encoding="utf-8", errors="replace").splitlines() if launch_file.is_file() else []
    watch_paths = (logs / "clock_steps.txt", log_root / (run + "_clock_steps.txt"))
    watch = next((p for p in watch_paths if p.is_file()), None)
    clock = watch.read_text(encoding="utf-8").splitlines() if watch else []
    clock_steps = [s for s in clock if "stepped" in s]
    monitor = json_file(log_root / (run + "_monitor.json"))
    out = {"run_id": run, "summary_saved": bool(summary), "harness_status": json_file(logs/"test_result.json").get("status")}
    out["mission"] = {k: summary.get(k) for k in (
        "scene", "strategy", "termination_reason", "completed", "verified_stop", "elapsed_sim_s", "distance_m",
        "registered_ids", "required_class_counts", "registered_class_counts", "recoveries", "sweeps_failed")}
    out["mission"].update(nav_102=sum(r["event"] == "finished" and r.get("kind") == "nav" and r.get("error") == 102 for r in ops),
                          tf_extrapolation_log_lines=sum("extrapolat" in s.lower() for s in launch) if launch_file.is_file() else None,
                          clock_steps=len(clock_steps) if any("watch started" in s for s in clock) else None,
                          clock_backward_steps=sum("stepped -" in s for s in clock_steps)
                              if any("watch started" in s for s in clock) else None,
                          monitor_report_saved=bool(monitor), monitor_stop_reason=monitor.get("stop_reason"),
                          clock_step_lines=clock_steps)
    out["perception"] = perception(logs, run)
    out["perception"]["b_start_logged_true"] = any("allow_class_only_detections=true" in s.lower() for s in launch)
    out["confirmation"] = confirm
    out["distance_to_frontier_m"] = dist
    out["walls"] = {k: summary.get(k) for k in ("wall_view_counts", "wall_view_rejection_reasons", "wall_total_m",
                         "wall_seen_m", "wall_abandoned_m", "wall_remaining_m")}
    selections = [r for r in adapter if r.get("event") == "wall_selection"]
    out["walls"]["selection_timings_s"] = {key: distances([r[key] for r in selections]) for key in
                                           ("compute_wall_s", "latency_wall_s", "latency_sim_s")}
    if summary.get("strategy", context.get("parameters", {}).get("strategy")) == "proposed":
        report = {k: summary.get(k) for k in ("proposed_alternatives_by_outcome", "proposed_alternatives_by_reason",
                    "proposed_throttled", "proposed_throttled_by_reason", "goal_switch_requests",
                    "effective_goal_switches", "switched_goal_reselections")}
        report["near_goal_discarded_results"] = (report["proposed_alternatives_by_reason"] or {}).get("near_goal", 0)
        report["near_goal_policy_holds_reconstructed"] = dist["strategy_hold_calls_inside_guard"]
        report["low_gain_near_goal_policy_holds_reconstructed"] = dist["low_gain_strategy_hold_calls_inside_guard"]
        report["switches"] = []
        reselected = [r for r in adapter if r.get("event") == "switched_goal_reselected"]
        for r in adapter:
            if r.get("event") != "proposed_alternative_result" or r["outcome"] != "switched":
                continue
            old, new, token = r["old_goal"], r["new_goal"], r["nav_token"]
            entry = {k: r.get(k) for k in ("at", "current_gain_m2", "expected_gain_m2", "score", "used_map_lag", "map_seq",
                                           "reachability", "travel_distance_m")}
            entry.update(old_id=old["goal_id"], new_id=new["goal_id"], old_nav_token=token,
                         robot_to_old_at_request_m=requested.get(token), robot_to_old_at_ack_m=applied.get(token),
                         new_to_old_m=separation((new["data"]["x"], new["data"]["y"]), old),
                         later_old_reselections=[q["at"] for q in reselected if q["at"] >= r["at"]
                                                 and q["previous_goal"]["goal_id"] == old["goal_id"]],
                         new_goal_arrivals=[t for t in arrivals.get(new["goal_id"], []) if t >= r["at"]])
            report["switches"].append(entry)
        out["proposed"] = report
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_id")
    parser.add_argument("--log-root", type=Path, default=BATCH / "runs")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = analyse(args.run_id, args.log_root)
    text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_bytes(text.encode("utf-8"))
    else:
        print(text, end="")
