# 待定参数清单

不预设数值。pilots 后冻结并记录配置版本；两策略共用参数应一致。

| 参数 | 用途 | 值 |
| --- | --- | --- |
| required_ids | 本次任务所需目标 ID | 待定 |
| mission_time_budget | 任务时间预算 | 待定 |
| goal_timeout | 导航目标超时 | 待定 |
| minimum_goal_hold | Proposed 最小目标保持时间 | 待定 |
| information_value_threshold | 当前目标/替代目标信息价值判据 | 待定 |
| viewpoint_sweep_budget | 到达视点后的扫描上限 | 待定 |
| confirmation_budget | 单次确认上限 | 待定 |
| valid_detection_count | 确认要求的重复有效检测次数 | 待定 |
| confirmation_retry_limit / cooldown | 确认重试次数和冷却 | 待定 |
| scan / camera / tf freshness | 各输入过期判定 | 待定 |
| recovery_budget | 恢复次数或时间上限 | 待定 |
| frontier_recheck_limit | frontier 耗尽后复查上限 | 待定 |
| stall_window / threshold | 持续停滞判定 | 待定 |

评估位置误差容限由小组统一冻结，仅用于独立评估，不代替运行时目标确认。
