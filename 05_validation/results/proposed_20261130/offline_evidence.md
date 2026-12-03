# 普通前沿的历史信息价值与途中可达性依据

## 阈值统计

对 `results/` 中八次指定运行，用 `nav_goals.jsonl` 的 `sent` 记录识别已发送的普通前沿导航，核对 `transitions.jsonl` 的 `SEND_NAV` token 和目标。每个 token 单独计段，包括恢复同一目标时发出的新 token。最短保持时间按状态机从 `SEND_NAV` 开始计算。把 `events.jsonl` 的 TICK 与对应 transition 按派发顺序和时间逐条配对，保留已满 5 s、处理前后仍在 NAVIGATING、未被同批高优先级事件压制的 TICK。V 取 TICK 的 `current_gain_m2`。motionfix 系列另核对 TICK 记录的增益缓存目标 ID 和 token。cp 旧 TICK 缺少这两个字段，按状态机活动导航段归属。

实际 ROS action 的 `sent` 较核心起点晚 0.198–0.801 s。若直接使用 ROS 发送后满 5 s 到首次取消请求或动作终态的窗口，两组分别只有 1,635 和 575 个样本，cp_loop_02 还会少计一个满足核心保持时间的导航段。两种口径在本批数据上的四档阈值命中段数相同。

V 的分位数按所有有效 TICK 计算，较长的导航段采样较多。各阈值列按段计数，同一段只要有一次 V 严格小于阈值，就计一次。分位数采用线性插值，单位均为 m²。两个组在采样窗口内均没有缺失、负值或非有限的 V，motionfix 系列未发现增益缓存归属不匹配。可从本目录执行 `python -B offline_gains.py` 复算。

| 运行 | 普通前沿段数 | 满 5 s 且有采样的段数 | TICK 数 | V 最小 / Q1 / 中位 / Q3 / 最大 | < 0.12 | < 0.25 | < 0.5 | < 1.0 |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| motionfix_branch_01 | 5 | 5 | 274 | 0 / 0.038 / 0.043 / 1.058 / 1.328 | 5 | 5 | 5 | 5 |
| motionfix_loop_01 | 8 | 8 | 423 | 0 / 0.023 / 0.143 / 1.143 / 1.638 | 7 | 8 | 8 | 8 |
| motionfix2_branch_02 | 3 | 3 | 128 | 0 / 0.123 / 0.730 / 1.300 / 1.368 | 2 | 3 | 3 | 3 |
| motionfix2_loop_01 | 10 | 10 | 454 | 0 / 0.045 / 0.438 / 0.545 / 2.183 | 8 | 8 | 9 | 10 |
| motionfix2_loop_02 | 6 | 6 | 411 | 0 / 0.060 / 0.413 / 0.983 / 2.243 | 6 | 6 | 6 | 6 |
| **motionfix 系列合计** | **32** | **32** | **1,690** | **0 / 0.040 / 0.353 / 0.916 / 2.243** | **28** | **30** | **31** | **32** |
| cp_branch_01 | 6 | 4 | 157 | 0 / 0.038 / 0.798 / 1.335 / 1.350 | 4 | 4 | 4 | 4 |
| cp_loop_01 | 9 | 7 | 241 | 0 / 0.033 / 0.330 / 0.495 / 1.938 | 5 | 6 | 7 | 7 |
| cp_loop_02 | 6 | 6 | 203 | 0 / 0.040 / 0.328 / 0.969 / 2.278 | 4 | 4 | 5 | 5 |
| **cp 系列合计** | **21** | **17** | **601** | **0 / 0.035 / 0.343 / 0.815 / 2.278** | **13** | **14** | **16** | **16** |

暂取 **T = 0.25 m²，pilot 后冻结**。以 motionfix 系列为依据，从 0.12 提到 0.25 增加了两段可能触发重估的导航。从 0.25 提到 0.5 只再增加一段，同时会排除预期增益处于 [0.25, 0.5) 的替代点。cp 系列受 WSL 时钟回跳和 TF 问题影响，单列供参考。短暂低于阈值的时刻可能落在两次实际策略评估之间。历史日志没有保存每个 TICK 在同图上的完整候选及可达性，不能重建实际可切换段数，也不能据此估算收益。[cp 运行报告](../class_position_20261129/validation.md) · [时钟排查](../wsl_clock_source_20261129/README.md)

## Jazzy 规划器抢占

在 WSL 中用 `dpkg-query -W` 查得 `ros-jazzy-nav2-planner` 为 `1.3.13-1noble.20260921.031801`，`ros-jazzy-nav2-util` 为 `1.3.13-1noble.20260921.024419`，`ros-jazzy-nav2-bt-navigator` 为 `1.3.13-1noble.20260921.031756`。安装的 planner 二进制包不含 `planner_server.cpp`，因此对照上游同版本标签的实现。

1. `PlannerServer` 将 `compute_path_to_pose` 注册到 `computePlan()`。该函数在等待 costmap 就绪后检查待抢占目标，`getPreemptedGoalIfRequested` 在抢占标志为真时调用 `accept_pending_goal()`。[Navigation2 1.3.13 planner_server.cpp](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_planner/src/planner_server.cpp)
2. 本机 `/opt/ros/jazzy/include/nav2_util/nav2_util/simple_action_server.hpp` 第 205–215 行处理活动目标期间的新请求，第 363–380 行在接受 pending 时会 abort 仍 active 的 current。原请求被抢占取决于请求到达与处理时序，两个客户端共享该 action，任一方都可能成为被中止的一方。[Navigation2 1.3.13 simple_action_server.hpp](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_util/include/nav2_util/simple_action_server.hpp)
3. 本机默认行为树 `navigate_to_pose_w_replanning_and_recovery.xml` 第 13–21 行将 `ComputePathToPose` 置于 1 Hz 的 `RateController` 下，恢复分支可清除全局代价地图再重试。[Navigation2 1.3.13 默认导航行为树](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)

因此途中替代选点采用共享 Frontier 的安全栅格连通性（从机器人到候选栅格的 `distances >= 0`），路程为该栅格路径的估算。Baseline 在正常选点时仍做 Nav2 预检。切换生效后由新导航请求正常使用 Nav2，若导航失败，沿用 `NAV_FAILED` 重新选点。抢占依据来自源码，本轮没有测量实际抢占频率或在线可达率。
