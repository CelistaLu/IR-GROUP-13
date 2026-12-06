# Inventory of parameters to be decided

No values are preset. They will be frozen after the pilots with the configuration version recorded; parameters shared by both strategies must be identical.

| Parameter | Purpose | Value |
| --- | --- | --- |
| required_ids | Target IDs required for this mission | TBD |
| mission_time_budget | Mission time budget | TBD |
| goal_timeout | Navigation goal timeout | TBD |
| minimum_goal_hold | Proposed minimum goal hold time | TBD |
| information_value_threshold | Information value criterion for current/alternative goals | TBD |
| viewpoint_sweep_budget | Upper limit of the sweep after arriving at a viewpoint | TBD |
| confirmation_budget | Upper limit of a single confirmation | TBD |
| valid_detection_count | Number of repeated valid detections required for confirmation | TBD |
| confirmation_retry_limit / cooldown | Number of confirmation retries and cooldown | TBD |
| scan / camera / tf freshness | Staleness criteria for each input | TBD |
| recovery_budget | Upper limit on recovery count or time | TBD |
| frontier_recheck_limit | Upper limit of rechecks after frontiers are exhausted | TBD |
| stall_window / threshold | Persistent stall criterion | TBD |

The tolerance for evaluation position error is frozen by the group; it is used only for independent evaluation and does not replace run-time target confirmation.
