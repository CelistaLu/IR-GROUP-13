"""Save the offline reports after the harness, then check the prerequisites for formal runs."""
import argparse
import json
from pathlib import Path
from analyse_pilot import analyse, json_file
from offline_truth import evaluate

HERE = Path(__file__).resolve().parent
SMOKE = "pilot_smoke_branch_baseline_01"


def save(path, value):
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def collect(run):
    logs = HERE/"runs"
    if not (logs/(run+"_monitor.json")).is_file():
        raise ValueError("Await runner shutdown before computing final metrics")
    m = analyse(run, logs)
    save(HERE/"metrics"/(run+".json"), m)
    save(HERE/"truth"/(run+".json"), evaluate(run, logs))
    if run == SMOKE:
        p, mission = m["perception"], m["mission"]
        ids = p["mapped_id_counts"]
        # A copies its configured ID into every publication; match that source
        # setting to the actual mapped ID column and observed publications.
        context = json_file(logs/run/"test_context.json")
        cmd = context["detector_commands"]["detector_continuous"]
        checks = {
            "at_least_two_detector_classes": len(p["published_by_class"]) >= 2,
            "empty_target_id": (ids.get("empty",0)>0 and not ids.get("nonempty")
                                and not any("target_id:=" in arg for arg in cmd)),
            "B_start_log_true": p["b_start_logged_true"],
            "B_context_bool_true": p["b_run_context_class_only"] is True,
            "valid_mapped_observations": p["mapped_valid"] > 0,
            "unexpected_target_or_class_zero": p["invalid_by_reason"].get("unexpected_target_or_class",0)==0,
            "C_confirmation_started": m["confirmation"]["started"]>0,
            "C_registered": bool(mission["registered_ids"]),
            "normal_termination": (m["harness_status"]=="passed" and mission["termination_reason"] in
                {"all_required_ids_registered","exploration_exhausted_incomplete","time_budget"}),
            "verified_stop": mission["verified_stop"] is True,
            "no_backward_clock_steps": (mission["monitor_report_saved"] and
                                        mission["clock_backward_steps"]==0 and not mission["monitor_stop_reason"])
        }
        save(HERE/"smoke_gate.json", {"run_id":run,"passed":all(checks.values()),"checks":checks})
    return m


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    report = collect(parser.parse_args().run)
    print(json.dumps(report["mission"], ensure_ascii=False))
