# Experiment protocol

Planned design: 3 layouts × 2 starts/headings × 3 actual measurement-noise seeds ×
2 strategies = 36 runs / 18 pairs. The manifest generator creates the schedule only.
Placement/orientation, sensing, observation sweeps, confirmation, navigation, recovery,
budget and scoring are identical within each pair; only information-based reassessment differs.
Specify the noise source and freeze parameters after pilots. A seed with no implemented
random process is not a repeated-noise experiment. Preserve failed attempts and retries.

Primary outcomes: unique correct required targets, first confirmation time, independently
evaluated mission success, completion time/distance and recorded position error.
Secondary: coverage, failures, recoveries, collisions and goal switches.
Do not report timeout as successful completion time. Runtime completion is a claim until
IDs and positions are checked offline. Do not add an online true-coverage stopping rule.

## Current tooling

```bash
python3 scripts/experiment_tools.py plan --out /tmp/group13-plan.csv
python3 scripts/experiment_tools.py prepare-run --root results --run-id pilot_001 --strategy baseline
python3 scripts/experiment_tools.py validate results/pilot_001
```

The last command intentionally fails for a newly prepared run: no mission has occurred.
The preparation command creates metadata, events.csv and targets.csv without overwriting
an existing run. D must implement actual simulator startup/reset, logging and run_one.

events.csv: simulation time, run ID, event, reason. Required end order:
mission_started → stop_triggered → stopped. There may be intermediate events.
targets.csv: unique marker ID, confirmation stamp, estimated map x/y, frame, image reference.
The validator checks chronology, finite values, run identity, deduplication and required
records. It does not verify target truth, image content, all sensor traces or mission success.
Summaries/plots and the truth-based evaluator remain explicit D/B tasks.

Keep saved maps, raw images/relative observations, robot pose traces, version/configuration,
noise settings and uncompleted target IDs with each actual run. Update metadata from
prepared to recorded only after capture; don't fabricate timestamps to pass validation.
