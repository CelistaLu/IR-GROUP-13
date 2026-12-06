# Experiment Records

36 runs are planned in total: 3 layouts (branch rooms, loop, blocked branch) × 2 start points × 3 measurement-noise seeds × 2 strategies.
Paired runs share sign positions/orientations, start point, seed and common configuration. Thresholds are frozen before the formal runs.

run_records stores the record of each run, and logs stores logs or an index of log locations. Using the same pair_id to link the two strategies is recommended.
Record unique correct targets, first confirmation time, completion rate, completion time/distance and target position error, plus coverage, failures and switch counts. Metric aggregation and plotting are led by D; C provides state and event evidence.

Keep failed runs and runs that did not reach thresholds; runtime completion is not the same as evaluation success. Evaluation success requires all required targets to be correctly identified and to reach the frozen position tolerance before the timeout.
