# Offline evaluation of run-local instance IDs

Updated 24 November 2026. This change addresses C's `C_VALVE_1` /
`C_VALVE_2` exports without requiring runtime access to world truth IDs.

## Contract for C

Continue exporting one final accepted record per runtime instance:

```text
target_id,class_label,stamp,x,y,z,frame_id,image_ref
```

- `target_id` is a nonempty run-local string, unique within the final export.
  Discovery order and spelling do not need to match the truth IDs.
- `class_label` is the measured category; do not replace it with the truth class.
- `stamp` is the positive confirmation time on the simulation clock.
- `x,y,z` are finite map-frame board-face-centre coordinates in metres;
  `frame_id=map`. Retain the observed z coordinate rather than inventing zero.
- `image_ref` is a nonempty saved evidence reference; retain the run's evidence
  directory with basename-only references.
- Export confirmed instances, not every frame. Same-frame/revisit association
  remains C's runtime responsibility; this offline evaluator cannot replace it.

The truth file keeps its original `id,class,frame=world,position=[x,y,z]` schema.
Truth position and measured position must refer to the same physical board point;
account for the model-origin/face-centre offset in the offline truth preparation.
All supplied truth instances remain required, including inaccessible ones in
the blocked scene. Do not shrink the denominator to the detected/reachable set.

## Matching and scoring

`score_targets(records, truth, alignment, tolerance)` now defaults to
`matching='class_position'`. The CLI uses the same default:

```bash
PYTHONPATH="$PWD/src/g13_localization" python3 scripts/evaluate_targets.py \
  --records confirmed_targets.csv --truth offline_truth.json \
  --alignment world_from_map.json --tolerance 0.10 --output new_scores.json
```

The numeric tolerance above illustrates invocation only. Freeze the agreed
3-D tolerance before experiments and use the same value for both strategies.
The alignment JSON requires `x,y,z,yaw,method`, with an independently established
world_from_map transform. Do not fit the transform from the target positions to
improve scores. The evaluator does not estimate or change alignment.

Offline only, each prediction is transformed to world. Matching edges require
the same class and 3-D distance at most the frozen tolerance. The exact one-to-one
assignment first maximizes the number of eligible matches, then minimizes total
distance. It uses small bitmask dynamic programming for this project's 3/6 truth
instances and adds no dependency beyond existing NumPy. Equal-cost ties use ID
ordering for reproducibility; ID spelling establishes no physical identity.
This avoids order-dependent greedy nearest-neighbor failures in the evaluator.
C's online association can still use its independently defined nearest-neighbor
rule and ambiguity handling; its distance gate is not this evaluation tolerance.

Each truth board and each prediction can match at most once. Consequently:

- Two VALVE boards discovered in reverse order can both pass under arbitrary IDs.
- Each truth board can score at most once. If two runtime IDs compete only for
  that same board, the extra prediction remains a false positive. This position-
  gated score does not independently prove physical identity when different truth
  boards fall within the same tolerance region.
- A wrong class, distant prediction or unsupported category remains unmatched,
  rather than being silently discarded. It contributes a false positive, while
  its unmatched truth board contributes a false negative.
- Missing truth instances remain false negatives.
- Repeated identical runtime IDs are invalid final exports and raise a validation
  error, as do missing evidence, invalid frames, nonfinite coordinates or times.

## Results

Existing top-level fields `targets`, `missing_ids`, `correct_unique_targets`,
`all_required_targets_correct` and `position_tolerance_m` remain available.

Each output entry retains C's original `target_id` and adds `matched_truth_id`.
Unmatched entries have null truth/error/class-correct fields, `correct=false`
and a reason; they are never omitted. `missing_ids` lists unmatched truth IDs,
while `unmatched_prediction_ids` lists unmatched runtime IDs. New count and score
fields report true positives, false positives, false negatives, precision, recall
and F1. No predictions yields zero precision/recall/F1. Full target correctness
requires every truth matched and no extra predictions.

This is joint class-and-location correctness. Matched entries' `class_correct`
is true by matching construction; do not report it as independent classification
accuracy. Matched position errors are threshold-conditioned; do not present them
as the localization error distribution of all predictions. Use miss/extra counts
alongside errors. Mission completion, time, verified stopping and termination
reasons still come from C/D, not this scorer.

## Legacy callers

Use `score_targets(..., matching='id')` or CLI `--matching id` to retain fixed-ID
behavior, including `unknown_confirmed_target`. Existing callers that need this
behavior must opt in explicitly; the new default deliberately supports runtime IDs.

## Runtime boundary

No runtime node imports this evaluator, and no truth lookup was added to A/B/C.

The mapper now accepts A's continuous-mode detections with `target_id=""` when
`class_label` occurs in the current scenario's configured `required_classes`.
The ID remains empty on `/inspection/mapped_observations`: B transforms the
observation at the original image time; C's `class_position` mode associates
observations and generates instance IDs such as `C_VALVE_1` after mapping.
Two same-class observations in one frame are forwarded independently. Their
empty IDs are not an identity or a deduplication key.

Nonempty input IDs still require an exact configured scene ID/class pair.
Unknown named IDs, wrong classes, stale/future observations, invalid poses,
bad reprojection errors, missing image references and unavailable image-time
TF remain rejected. Empty input IDs are not accepted as final confirmed export
IDs: C must assign nonempty unique instance IDs before offline scoring.

The optional B `observation_markers` preview still displays only known scene IDs;
anonymous observations are available on the mapped topic and in recorder rows,
but do not receive preview instance markers. C owns confirmed-target markers.
Final confirmed output topics and joint live acceptance remain integration work.

## Validation

All 73 existing/new offline tests passed on 24 November, including a CLI test and
an exhaustive small-assignment oracle over 40 seeded cases. Tests cover reversed
same-class discovery order, ID-name independence, one-to-one matching, a greedy
assignment counterexample, ties under input permutation, duplicate instances,
wrong classes, far/extra/missing predictions, 3-D alignment, malformed truth and
records, legacy mode and output overwrite protection. These are deterministic
scorer tests, not real mission results. Re-run with `bash scripts/test_offline.sh`.

On 30 November, all 77 offline tests passed after the anonymous-input change.
The four added tests cover allowed scene classes (including repeated-class
inventories), rejected anonymous classes, strict named-ID matching, and unchanged
time/frame/pose/evidence/reprojection guards. The mapper's existing queue and
output code are unchanged, so input IDs and original image stamps remain intact.
The continuous A detector plus B mapper plus C mission has not been rerun as a
full live integration test for this change.
