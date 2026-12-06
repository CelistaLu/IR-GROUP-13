#!/usr/bin/env python3
"""Rebuild the original C v4 freeze from its recorded source hashes and reference runs."""
import argparse
import hashlib
import json
from pathlib import Path

COMMIT = "4749fd142502a6d72d547b0f14ecac8ef15ca1ea"
ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, default=HERE / "c_freeze_manifest.json")
args = parser.parse_args()
# 12-03 fourth-version runs (branch scene, both strategies).
REFERENCE = {"proposed": "v4_branch_proposed_01", "baseline": "v4_branch_baseline_01"}
# Differ per run or per machine by design; checked separately or not at all.
RUN_SPECIFIC = {"run_id", "output_root", "scene", "strategy", "slam_params_file", "scenarios_file"}
# Files whose content (not path) is frozen; run_context.json records their SHA256.
CONTEXT_HASHES = ("scenarios_sha256", "slam_sha256")
SLAM_KEYS = ["loop_match_minimum_response_coarse", "loop_match_minimum_response_fine",
             "loop_match_minimum_chain_size", "loop_search_maximum_distance",
             "loop_search_space_dimension", "minimum_travel_distance", "minimum_travel_heading"]


def read_record(run, filename):
    return json.loads((HERE / "reference_runs" / run / filename).read_bytes())


def text_blob_sha256(path):
    # These Git text blobs have LF endings even in a CRLF working copy.
    return hashlib.sha256((ROOT / path).read_bytes().replace(b"\r\n", b"\n")).hexdigest()


baseline = REFERENCE["baseline"]
# run_live_test.py hashed every Python source used by this original v4 run.
test_context = read_record(baseline, "test_context.json")
if test_context["run_id"] != baseline:
    raise SystemExit("wrong baseline source record")
sources = dict(sorted(test_context["mission_source_sha256"].items()))
contexts = {k: read_record(run, "run_context.json") for k, run in REFERENCE.items()}
params = {k: c["parameters"] for k, c in contexts.items()}
context_hashes = {}
for key in CONTEXT_HASHES:
    if contexts["baseline"][key] != contexts["proposed"][key]:
        raise SystemExit(f"reference runs disagree on {key}")
    context_hashes[key] = contexts["baseline"][key]
for strategy, values in params.items():
    if (values.get("run_id") != REFERENCE[strategy] or values.get("strategy") != strategy
            or values.get("slam_params_file") != ""):
        raise SystemExit(f"reference run for {strategy} is not a pinned default run")
proposed_only = sorted(set(params["proposed"]) - set(params["baseline"]))
if set(params["baseline"]) - set(params["proposed"]) or any(not k.startswith("proposed.") for k in proposed_only):
    raise SystemExit("unexpected parameter-set difference between strategies")
common = {}
for key in sorted(set(params["baseline"]) - RUN_SPECIFIC):
    if params["baseline"][key] != params["proposed"][key]:
        raise SystemExit(f"reference runs disagree on {key}")
    common[key] = params["baseline"][key]

slam_actual = read_record(baseline, "slam_actual_params.json")["parameters"]
integration = "06_experiments/mission_integration_20261124"

manifest = {
    "purpose": "C side of the formal-run freeze, fourth version (2026-12-03: a successful far confirmation is held as provisional instead of registered; a near confirmation registers and replaces it; provisional signs get near revisits; remaining provisional results are registered as far fallbacks at mission end). Replaces c_freeze_20261203, c_freeze_20261203_v2 and c_freeze_20261203_v3 for runs from now on. Check every formal run with check_c_freeze.py.",
    "replaces": "c_freeze_20261203_v3 (commit 25c3d6f); c_freeze_20261203_v2 (commit df89566); c_freeze_20261203 (commit ab5b10d)",
    "c_commit": COMMIT,
    "mission_source_sha256": sources,
    "mission_yaml_sha256": text_blob_sha256("03_src/ros/g13_mission/config/mission.yaml"),
    "teammate_source_versions": test_context["teammate_source_versions"],
    "teammate_record_sha256": {f"{integration}/{name}": text_blob_sha256(f"{integration}/{name}")
                               for name in ("source_versions.json", "teammate_sources_sha256.json")},
    "run_options": {"test": "search", "detector_mode": "continuous", "detector_revision": "18ed6ef",
                    "association_mode": "class_position", "wall_view_requested": True,
                    "test_spin_max_rad_s": 0.5, "slam_params_file": "not passed",
                    "strategy": ["baseline", "proposed"], "scene": ["branch", "loop", "blocked"]},
    "mission_parameters_common": common,
    "mission_parameters_proposed_only": {k: params["proposed"][k] for k in proposed_only},
    "mission_parameters_run_specific": sorted(RUN_SPECIFIC),
    "run_context_sha256": context_hashes,
    "slam_runtime_parameters": {k: slam_actual[k] for k in SLAM_KEYS},
    "b_slam_yaml_sha256": hashlib.sha256(
        (ROOT / integration / "members/yuxuan_lu/localization/src/g13_localization/config/slam.yaml").read_bytes()).hexdigest(),
    "reference_runs": REFERENCE,
}
args.output.write_bytes((json.dumps(manifest, indent=2, ensure_ascii=False) + "\n").encode("utf-8"))
print(f"{args.output}: {len(sources)} source files, {len(common)} common + {len(proposed_only)} Proposed-only parameters")
