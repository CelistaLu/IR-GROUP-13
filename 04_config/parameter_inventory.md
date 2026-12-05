# Pending Parameter List

No values are preset. They are frozen after the pilots and the configuration version is recorded; parameters shared by the two strategies must be identical.

| Parameter | Purpose | Value |
| --- | --- | --- |
| required_ids | Target IDs required for this mission | TBD |
| mission_time_budget | Mission time budget | TBD |
| goal_timeout | Navigation goal timeout | TBD |
| minimum_goal_hold | Minimum goal hold time for Proposed | TBD |
| information_value_threshold | Information-value criterion for the current goal vs. an alternative goal | TBD |
| viewpoint_sweep_budget | Sweep limit after arriving at a viewpoint | TBD |
| confirmation_budget | Limit for a single confirmation | TBD |
| valid_detection_count | Number of repeated valid detections required for confirmation | TBD |
| confirmation_retry_limit / cooldown | Confirmation retry count and cooldown | TBD |
| scan / camera / tf freshness | Staleness criterion for each input | TBD |
| recovery_budget | Limit on recovery count or time | TBD |
| frontier_recheck_limit | Recheck limit after frontiers are exhausted | TBD |
| stall_window / threshold | Criterion for persistent stagnation | TBD |

The position-error tolerance for evaluation is frozen jointly by the group and is used only for independent evaluation; it does not replace runtime target confirmation.
