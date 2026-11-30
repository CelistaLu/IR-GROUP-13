# A continuous detector → B mapper → C baseline

This is a full integration pilot on the original branch map, not one of the
formal baseline/proposed experiments. Every attempt, including failure, is kept.

## Versions and contract

- A: `ea4a210d1a1e2c88aa603d8e402f8e90d78812e9` (one continuous detector).
- B runtime/evaluator: `38766d69e7a579fe102b39776d63cd57ca2e5015`.
- C: `b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b` (baseline, class_position).

A publishes real camera detections with empty target IDs. B validates their
scenario classes and observation quality, transforms at the original image time,
and keeps the empty ID. C confirms observations and assigns C_* instance IDs.
B's optional legacy preview markers do not display anonymous observations;
C owns the confirmed-target markers and final exports.

The C runtime, board positions, camera calibration and default B SLAM YAML are
unchanged. C's tested simulation-copy helper sets only Nav2 Spin maximum speed
to 0.5 rad/s in the run's private simulation copy. Wall viewing, turn compensation,
confirmation limits and the 600 s simulation budget use C's current settings.

`prepare_abc_harness.py` first verifies the SHA256 of the original C harness.
It writes a sibling copy and changes only the search detector-launch block:
three manually labelled detector processes become one anonymous continuous node.
The original entry point remains intact. The exact diff and adapted harness are
preserved in `abc_adapter/`. Strict all-target completion and verified stop remain
the harness criterion; the motion-only validation flag is not used.

## Local Ubuntu/Jazzy replay

Use this integration branch's B workspace and install its ROS dependencies first
(the cloud workflow lists the complete dependency/build procedure). Then:

```bash
bash scripts/start_abc_local.sh "$HOME/G13_ABC_pilot_01"
```

The directory must be new. The helper obtains the pinned commits, extracts the
sources into that directory, builds B+C, runs B's offline suite, prepares the
single-detector entry, then runs the full mission with a passive probe. Existing
working copies are not switched or overwritten. ROS domain 211 and an isolated
Gazebo partition are used; run one integration attempt at a time on that domain.
Use a different output directory for every subsequent attempt.

Raw A/B observations, original image-time TF queries, scan/clock/TF/SLAM CPU,
association traces, C action/confirmation/registration logs, actual parameters,
images, final map, targets CSV/JSON and recorder metadata are preserved.

## Acceptance and offline audit

The protocol check requires anonymous detections to reach valid mapped
observations with original stamps and no unexpected_target_or_class rejections.
The mission check requires three confirmed records, normal completed status,
verified stop, closed recorder metadata, and evidence images that exist.
Lower-level controller errors and retries are counted separately from final
NavigateToPose success. Passing the harness is not proof of zero internal errors.

After extracting an Actions artifact, run the offline audit with B's source or
installed package available on PYTHONPATH:

```bash
python3 scripts/analyze_abc_integration.py EXTRACTED_ARTIFACT_ROOT --output NEW_REPORT.json
```

It reads world truth only after shutdown. Alignment is fixed from the declared
branch spawn (-2,0,0.01,0), never fitted to predictions. Truth is the original
graphic face center. A 0.10 m 3-D gate is a diagnostic example fixed before
inspecting output, not an agreed formal scoring threshold. The audit reports
geometric scoring separately from mission completion; a 3/3 registration result
must not conceal position errors or extra predictions.

## First complete live result — 30 November 2026

Actions run: https://github.com/CelistaLu/IR-GROUP-13/actions/runs/46471923034

Integration code: `0ffbafc4d7674d9fc21d73e85dd4c97a3c3a6468`.
Run ID: `abc_branch_01`. B+C built, B's 77 offline tests passed, the hash-checked
single-detector adapter passed, and the full live harness and passive probe both
returned 0. No synthetic detections or edited sign placements were used.

| Check | Observed result |
| --- | --- |
| A detections | 109 real image-derived detections; all IDs empty |
| Classes | EXIT 34, VALVE 40, ELECTRIC 35 |
| B mapping | 109/109 valid; same counts and image stamps; no ID/class rejections |
| Recorder observation rows | 109 |
| C final registration | C_ELECTRIC_1, C_EXIT_1, C_VALVE_1; 3/3, none missing |
| Mission simulation time | 134.595 s, start 3.009 / end 137.604 |
| Wheel-odometry path length | 10.513 m |
| Final NavigateToPose results | 3/3 succeeded, no aborts |
| Controller future-TF errors | 0 |
| Confirmations / recoveries / failed sweeps | 4 / 0 / 0 |
| Stopping | verified_stop=true, all_actions_terminal=true |
| Recorder | closed; all 3739 mission-window pose rows had map_valid=true |
| Sampled original-image-time TF in mission | map 237/237, odom 237/237 |
| Maximum mission map→odom receipt interval | 107.378 ms wall time |
| System/monotonic steps over 0.1 s | None observed |

The first EXIT confirmation timed out; an offset retry succeeded. Align-mode
confirmation heading errors were approximately 4.77°, 6.03° and −0.006°. The
EXIT retry deliberately used an offset and ended 10.19° away from the straight
aim direction. This is recorded for C's motion review; the pilot does not claim
that every motion-geometry threshold was independently accepted.

After shutdown, the fixed-alignment offline audit matched all three C IDs to the
original world signs. 3-D face-center errors: ELECTRIC 3.55 cm, EXIT 1.16 cm,
VALVE 5.80 cm. All are inside the predeclared 0.10 m diagnostic gate. This gate
is still not the group's frozen formal scoring rule. The three referenced
320×240 PNG evidence images exist and decode successfully.

Raw data artifact ID: `15403858049`, SHA256:
`4795420f51c6d9b3d057247b1fe03c60623bd2f7d907b8454ca46816376d8f91`.
The complete raw artifact is retained in Actions for 30 days. Portable audit,
target CSV, summary and parameter/version snapshots are in `docs/abc_evidence/`.
SIGINT-related process exit -2 lines remain in cleanup logs; normal measured stop
and closed metadata do not mean every process returned exit code 0.

An earlier setup attempt, Actions run `46470275831`, built B+C but failed one
of B's 77 tests because A's `simulation/scripts` directory had been omitted from
the sparse checkout. No simulator mission started in that attempt. The asset
download scope was corrected without skipping tests or changing runtime code.
Its build logs remain archived.

This is one unseeded branch-map success, not a success-rate estimate, three-map
acceptance, or baseline/proposed comparison. Proposed is not implemented in the
pinned C source. Next validation should cover the six-sign loop/blocked maps,
same-class instance association and repeated runs using the same version set.
