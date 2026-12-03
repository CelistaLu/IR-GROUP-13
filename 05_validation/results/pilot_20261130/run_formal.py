"""Run the fixed scene/strategy order after the separate smoke gate passes."""
import json
from pathlib import Path
import subprocess
import sys
from collect_run import collect, HERE

RUNS = HERE/"runs"


def read(path):
    return json.loads(path.read_text())


def attempt(scene, strategy, run_id, domain):
    path = RUNS/(run_id+"_monitor.json")
    if not path.is_file():
        result = subprocess.run([sys.executable,"-B",str(HERE/"run_one.py"),scene,strategy,run_id,str(domain)])
        if not path.is_file():
            raise SystemExit(f"Stopped at {run_id}. Preflight or monitor returned {result.returncode}")
    monitor = read(path)
    stats = collect(run_id)
    print(json.dumps({"run_id":run_id, **stats["mission"]}), flush=True)
    if monitor["clock_backward_steps"] or monitor["stop_reason"]:
        raise SystemExit(f"Stopped at {run_id} due to clock or disk monitor: {monitor}")
    result = RUNS/run_id/"test_result.json"
    harness = read(result) if result.is_file() else {}
    # Preserve outcomes such as stagnation, incomplete inventory, navigation or
    # recovery failures. Retry only absence/interruption of the infrastructure.
    return (not stats["summary_saved"] or not harness
            or bool(harness.get("harness_timeout_or_launcher_exit"))
            or stats["mission"]["termination_reason"] == "startup_not_ready")


def main():
    if not read(HERE/"smoke_gate.json")["passed"]:
        raise SystemExit("Smoke gate is not satisfied")
    domain = 162
    for scene_index, scene in enumerate(("branch","loop")):
        for repeat in (1,2):
            for strategy_index, strategy in enumerate(("baseline","proposed")):
                run_id = f"pilot_{scene}_{strategy}_{repeat:02d}"
                incomplete = attempt(scene,strategy,run_id,domain)
                domain += 1
                if incomplete:
                    retry_file = RUNS.glob(f"pilot_{scene}_{strategy}_*_retry_monitor.json")
                    if not list(retry_file):
                        attempt(scene,strategy,run_id+"_retry",170+2*scene_index+strategy_index)


if __name__ == "__main__":
    main()
