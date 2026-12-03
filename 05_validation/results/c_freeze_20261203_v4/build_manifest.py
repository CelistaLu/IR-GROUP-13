#!/usr/bin/env python3
"""Build C's fourth freeze manifest (far confirmations held as provisional; near registration first, far fallback at the end) from its git commit and two reference runs.

Run from the C repository root:  python3 05_validation/results/c_freeze_20261203_v4/build_manifest.py
Reads git objects and existing run records only; changes nothing else.
"""
import hashlib
import json
from pathlib import Path
import subprocess

COMMIT = "4749fd1"
ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).with_name("c_freeze_manifest.json")
# 12-03 fourth-version runs (branch scene, both strategies).
REFERENCE = {"proposed": "v4_branch_proposed_01", "baseline": "v4_branch_baseline_01"}
# Differ per run or per machine by design; checked separately or not at all.
RUN_SPECIFIC = {"run_id", "output_root", "scene", "strategy", "slam_params_file", "scenarios_file"}
# Files whose content (not path) is frozen; run_context.json records their SHA256.
CONTEXT_HASHES = ("scenarios_sha256", "slam_sha256")
SLAM_KEYS = ["loop_match_minimum_response_coarse", "loop_match_minimum_response_fine",
             "loop_match_minimum_chain_size", "loop_search_maximum_distance",
             "loop_search_space_dimension", "minimum_travel_distance", "minimum_travel_heading"]


def git(*args, text=True):
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True, text=text).stdout


def blob_sha256(path):
    return hashlib.sha256(git("show", f"{COMMIT}:{path}", text=False)).hexdigest()


full = git("rev-parse", COMMIT).strip()
tracked = git("ls-tree", "-r", "--name-only", COMMIT, "--", "03_src").split()
# Same file set as run_live_test.py's mission_source_sha256: every .py under 03_src.
sources = {p: blob_sha256(p) for p in sorted(tracked) if p.endswith(".py")}

contexts = {k: json.loads((ROOT / "results" / run / "run_context.json").read_text())
            for k, run in REFERENCE.items()}
params = {k: c["parameters"] for k, c in contexts.items()}
context_hashes = {}
for key in CONTEXT_HASHES:
    if contexts["baseline"][key] != contexts["proposed"][key]:
        raise SystemExit(f"reference runs disagree on {key}")
    context_hashes[key] = contexts["baseline"][key]
for strategy, values in params.items():
    if values.get("strategy") != strategy or values.get("slam_params_file") != "":
        raise SystemExit(f"reference run for {strategy} is not a pinned default run")
proposed_only = sorted(set(params["proposed"]) - set(params["baseline"]))
if set(params["baseline"]) - set(params["proposed"]) or any(not k.startswith("proposed.") for k in proposed_only):
    raise SystemExit("unexpected parameter-set difference between strategies")
common = {}
for key in sorted(set(params["baseline"]) - RUN_SPECIFIC):
    if params["baseline"][key] != params["proposed"][key]:
        raise SystemExit(f"reference runs disagree on {key}")
    common[key] = params["baseline"][key]

log = ROOT / "05_validation/results/far_provisional_20261203/runs" / REFERENCE["baseline"]
slam_actual = json.loads((log / "slam_actual_params.json").read_text())["parameters"]
integration = "06_experiments/mission_integration_20261124"

manifest = {
    "purpose": "C side of the formal-run freeze, fourth version (2026-12-03: a successful far confirmation is held as provisional instead of registered; a near confirmation registers and replaces it; provisional signs get near revisits; remaining provisional results are registered as far fallbacks at mission end). Replaces c_freeze_20261203, c_freeze_20261203_v2 and c_freeze_20261203_v3 for runs from now on. Check every formal run with check_c_freeze.py.",
    "replaces": "c_freeze_20261203_v3 (commit 25c3d6f); c_freeze_20261203_v2 (commit df89566); c_freeze_20261203 (commit ab5b10d)",
    "c_commit": full,
    "mission_source_sha256": sources,
    "mission_yaml_sha256": blob_sha256("03_src/ros/g13_mission/config/mission.yaml"),
    "teammate_source_versions": json.loads(git("show", f"{COMMIT}:{integration}/source_versions.json")),
    "teammate_record_sha256": {f"{integration}/{name}": blob_sha256(f"{integration}/{name}")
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
OUT.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
print(f"{OUT.name}: {len(sources)} source files, {len(common)} common + {len(proposed_only)} Proposed-only parameters")
