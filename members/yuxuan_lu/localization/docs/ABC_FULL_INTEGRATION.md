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

The first live result will be appended after the run finishes.
