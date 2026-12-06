#!/usr/bin/env python3
"""Check that one formal run used C's frozen code, parameters and run options.

    python3 check_c_freeze.py --log <log-root>/<run_id> --results <repo>/results/<run_id>

Reads the run's records only (test_context.json, run_context.json and, when the run
used --record-slam-inputs, slam_actual_params.json). Standard library only.
Exit code 0 = every check passed, 1 = at least one FAIL.
"""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--log", type=Path, required=True, help="the run's directory under --log-root")
parser.add_argument("--results", type=Path, required=True, help="results/<run_id> in the C clone")
parser.add_argument("--manifest", type=Path, default=Path(__file__).with_name("c_freeze_manifest.json"))
parser.add_argument("--submission", action="store_true",
                    help="check a new run from the path-corrected submission checkout")
args = parser.parse_args()

frozen = json.loads(args.manifest.read_text(encoding="utf-8"))
context = json.loads((args.log / "test_context.json").read_text())
run = json.loads((args.results / "run_context.json").read_text())
params = run["parameters"]
failures, warnings = [], []


def expect(label, actual, wanted):
    if actual != wanted:
        failures.append(f"{label}: got {actual!r}, frozen {wanted!r}")


def diff_dict(label, actual, wanted):
    for key in sorted(set(actual) | set(wanted)):
        if key not in actual:
            failures.append(f"{label}: {key} missing")
        elif key not in wanted:
            failures.append(f"{label}: {key} not in the frozen set")
        elif actual[key] != wanted[key]:
            failures.append(f"{label}: {key} = {actual[key]!r}, frozen {wanted[key]!r}")


# 1. C source files (same file set and hashing as run_live_test.py) and teammate versions.
sources = frozen["mission_source_sha256"]
if args.submission:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    from source_integrity import submission_hashes
    sources = submission_hashes(sources, "c_source_sha256")
diff_dict("C source sha256", context.get("mission_source_sha256", {}), sources)
expect("teammate_source_versions", context.get("teammate_source_versions"), frozen["teammate_source_versions"])

# 2. Run options set by the test entry.
options = frozen["run_options"]
for key in ("test", "detector_mode", "detector_revision", "association_mode",
            "wall_view_requested", "test_spin_max_rad_s"):
    expect(f"run option {key}", context.get(key), options[key])
expect("run option scene", context.get("scene") in options["scene"], True)
commands = [str(part) for part in context.get("launch_command", []) + context.get("mission_command", [])]
if any("slam_params_file:=" in part for part in commands):
    failures.append("run option: --slam-params-file was passed")
if any("wall.enabled:=false" in part for part in commands):
    failures.append("run option: --no-wall-view was passed")

# 3. Mission parameters actually loaded by the node.
strategy = params.get("strategy")
expect("parameter strategy is baseline/proposed", strategy in options["strategy"], True)
expect("parameter slam_params_file", params.get("slam_params_file"), "")
expect("parameter run_id matches test_context", params.get("run_id"), context.get("run_id"))
wanted = dict(frozen["mission_parameters_common"])
if strategy == "proposed":
    wanted.update(frozen["mission_parameters_proposed_only"])
loaded = {k: v for k, v in params.items() if k not in frozen["mission_parameters_run_specific"]}
diff_dict("mission parameter", loaded, wanted)
for key, value in frozen["run_context_sha256"].items():
    expect(f"run_context {key}", run.get(key), value)

# 4. SLAM parameters read from the running slam_toolbox (only with --record-slam-inputs).
slam_file = args.log / "slam_actual_params.json"
if slam_file.exists():
    actual = json.loads(slam_file.read_text()).get("parameters", {})
    for key, value in frozen["slam_runtime_parameters"].items():
        expect(f"slam_toolbox {key}", actual.get(key), value)
else:
    warnings.append("slam_actual_params.json not found (run without --record-slam-inputs?); SLAM values not checked")

print(f"run {context.get('run_id')} ({strategy}, {context.get('scene')}) against C freeze {frozen['c_commit'][:7]}")
if args.submission:
    print("C source profile: path-corrected submission")
for line in warnings:
    print("WARN", line)
for line in failures:
    print("FAIL", line)
print("RESULT", "PASS" if not failures else f"FAIL ({len(failures)})")
raise SystemExit(1 if failures else 0)
