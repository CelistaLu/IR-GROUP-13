# S1 SLAM configuration — 2 December 2026

The default `src/g13_localization/config/slam.yaml` adopts the tested S1 parameter
values. This is a configuration decision supported by simulation evidence, not
a claim of complete mission acceptance or superiority of an exploration strategy.

## Parameter scope

| Parameter | Previous S0 effective value | S1 |
| --- | ---: | ---: |
| loop_match_minimum_response_coarse | 0.35 | 0.5 |
| loop_match_minimum_response_fine | 0.45 | 0.6 |
| loop_match_minimum_chain_size | 10 | 20 |
| loop_search_maximum_distance | 3.0 | 1.5 |
| loop_search_space_dimension | 8.0 | 4.0 |

The S0 loop values were slam_toolbox defaults, not explicit keys in B's YAML.
Every other supplied B parameter is retained, including node distance 0.05 m,
heading 0.05 rad, minimum time interval 0.1 s, transform timeout 0.2 s and TF
publication period 0.02 s. S1 does not enable `restamp_tf`; the tested effective
value is false. The scene inventories, task rules and mapper are unchanged.

The reviewed C candidate is `04_config/slam_variants/S1.yaml`, SHA256
`d6727ce9b04783d6a152d51585bf3f4e5dacdc51f9fdad2ac5fdb3cebf5f1ef8`.
B's YAML has the same supplied parameter values, with different comments.
Both Baseline and Proposed must use the same configuration for paired experiments.

## B's same-input replay evidence

Eight full 1x replays were run on Ubuntu 24.04.5 / ROS Jazzy / ARM64 QEMU,
six vCPUs, slam_toolbox `2.8.5-1noble.20261106.034518`. C's AMD64 reference
build was `2.8.5-1noble.20260915.204151`; the tool explicitly recorded and
accepted the build difference. The input manifest and all 18 files in nine
recordings matched. Input records were saved after the initial six replays,
before the last two, rather than claimed as contemporaneous initial records.

| Input | Parameters | Jumps | Graph nodes | Ceres solves / time clusters | World wall agreement <=10 cm | Pilot agreement <=10 cm |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| jump capture | S0 | 1 | 745 | 2 / 1 | 39.15% | 34.52% |
| jump capture | S1 | 0 | 745 | 1 / 1 | 91.17% | 97.41% |
| jump capture | S2 | 0 | 160 | 1 / 1 | 82.89% | 99.22% |
| no-jump control | S0 | 0 | 901 | 18 / 2 | 96.93% | 98.53% |
| no-jump control | S1 | 0 | 901 | 2 / 2 | 99.85% | 98.40% |
| no-jump control | S2 | 0 | 213 | 1 / 1 | 93.90% | 99.47% |
| high-solve control | S0 | 0 | 894 | 40 / 3 | 96.98% | 98.03% |
| high-solve control | S1 | 0 | 894 | 1 / 1 | 96.83% | 94.82% |

S0 reproduced the approximately 1.116 m false correction at mission 599 s;
S1/S2 did not accept that correction. High-solve S1 optimised at 237.62 s,
whereas S0's three time clusters occurred at 561–588 s. The same correct
closure constraints are not proven to survive. Ceres time clusters are a
log-based proxy for events, not ground-truth labels for correct loop constraints.

S1 is preferred for its smaller intervention: it retains the existing node
density and sequential-matching setup. Map-quality ranking depends on the
reference, so these numbers do not establish blanket S1 superiority over S2.
S2 also changes node spacing and matching-chain extent.

Agreement is a one-way occupied-cell distance to a reference, evaluated in the
recorded frame; it is not coverage or mission success. Additional best rigid
fits are diagnostic only and never replace raw metrics. C's fitted residual
analysis of the high-solve recording found 0 cells beyond 10 cm for S0 versus
84/3534 (2.4%) for S1, maximum 16.8 cm. Thus S1 may trade a metre-scale false
closure for 10–17 cm local inconsistency; all those cells were within 25 cm.
The five bundled changes do not identify one uniquely responsible parameter.

## C's branch/blocked online regression

The handoff `C_to_B_S1_materials_20261202.zip` contains four Gazebo runs.
The compact independent review is [S1_REGRESSION_AUDIT_20261202.json](S1_REGRESSION_AUDIT_20261202.json).
Both manifests passed: 1,775 outer entries and 1,765 regression entries.
Each run's 67 source hashes matched the supplied source snapshot. Active-node
reads matched all seven experimental parameter values. An independent audit
recomputed raw wall agreement and the two-second TF translation maxima.

| Scene / strategy | Registered | Completed | End reason | Max 2 s map->odom change | Raw wall agreement <=10 cm |
| --- | --- | --- | --- | ---: | ---: |
| branch / Baseline | 3/3 | true | all registered | 0.137 m | 99.91% |
| branch / Proposed | 3/3 | true | all registered | 0.121 m | 89.76% |
| blocked / Baseline | 4/6 | false | time budget | 0.274 m | 79.14% |
| blocked / Proposed | 3/6 | false | time budget | 0.292 m | 94.27% |

All four recorded zero jumps, verified stop, terminal actions and closed B
recorders. Branch had no accepted loop closures; it is a compatibility check,
not a test of tightening loop acceptance. Blocked had no S0 paired control.
Each scene/strategy has only one run and seeds were not controlled.
The `--motion-validation` harness accepts budget termination plus verified stop;
its `passed` status does not turn blocked `completed=false` into mission success.
Zero navigation 102/103 counts do not mean the logs contain no planner/controller
warnings. Three pre-existing C unit failures due to missing maps remain recorded.

## Blocked inventory and missing targets

Keep the six-target inventory and original completion rule. A's supplied
`blocked_mission_contract.json` makes `loop_sign_valve_02` an occluded negative
control: the 0.9 m barrier exceeds camera height <=0.234 m. The main result
therefore remains 4/6 or 3/6 and incomplete. Observable-target fractions 4/5
and 3/5 may be secondary offline diagnostics, never substituted silently.

Both runs missed the observable `loop_sign_electric_04`; Proposed also missed
`loop_sign_electric_05`. C's visibility analysis indicates short distant views
for the former and oblique views for the latter. It is a two-dimensional
geometric diagnostic, not a replay of all camera frames or proof of a detector
root cause. Runtime truth remains disallowed; these labels are post-run only.

## Reproduction/version limits and handoff to D

- B base before this change: `38766d69e7a579fe102b39776d63cd57ca2e5015`.
- C's online harness recorded a locally modified B workspace based on
  `f688e69`, rather than an exact run of this B branch. The handoff identifies
  those local changes but does not supply a complete B runtime snapshot.
  Parameter validation must not be described as a new full-stack run of this PR.
- C runs used `b66dd8a` plus uncommitted changes. The supplied `source_at_run`
  and patch identify them, but the currently pushed C head still does not
  contain them. C must publish a corresponding source commit before D can
  reproduce these task runs from a normal repository checkout.
- These runs used continuous detector A `ea4a210`; A's newer `18ed6ef` is a
  different perception version and needs a fresh integration check. Do not
  attribute its behaviour to these old runs.
- D should use one explicitly pinned A/B/C set, verify the active five S1 keys,
  record build/version data, test all three scenes, preserve incomplete/failed
  outcomes, and check image-time TF, instance counts, stopping and closed logs.
- Existing cloud pilot PR #7 extracts the old B commit `38766d69`; fetching
  that pilot does not automatically select this updated S1 default.

Raw logs, images and absolute workstation paths stay in the private handoff;
only a compact audit is tracked here. S1 is an adopted working default, not an
assertion that all targets, all sensor versions or longer/physical tasks pass.

## Checks for this configuration patch

B's existing 77 offline tests pass. Parsed YAML matches all supplied values in
C's reviewed S1 candidate; the original B key/value pairs are retained and only
the five loop-closure keys are added. No new Gazebo run was performed in the
development container, which has no ROS installation. The recorded simulation
evidence above supplies the runtime validation scope.
