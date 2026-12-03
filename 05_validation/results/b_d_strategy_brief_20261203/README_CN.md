# C → B / D：策略参数、启动命令与任务规则（2026-12-03）

给 B 和 D 跑批量实验用。C 负责解释策略、分析异常；批量运行由 B 和 D 负责。

- 本说明最初只描述现有代码。**12-03 晚 C 两次修改确认规则并重新冻结**，当前版本是 `25c3d6f`（第三版），冻结清单见 [c_freeze_20261203_v3](../c_freeze_20261203_v3/README_CN.md)；改了什么见 §4.1、§5.4 和分支 README §4.1、§4.2。
- 所有结果都来自 Gazebo 仿真，不是实体机器人。
- 搭建工作区和版本核对见 12-02 交给 D 的复测说明 `README_for_D_CN.md`（单独交付，没有上传到本分支）。本文不重复。
- **评分规则以本文第 8 节为准。** 那是 12-03 小组确认的版本；D 说明里给 blocked 指定的真值文件是错的，见 8.3。

## 0. 先说结论

1. **C 的版本已更新为 `25c3d6f`（12-03 第三次冻结）。** 相对第一次冻结的 `ab5b10d`，新增 3 个参数（`sign.max_confirm_range_m` = 2.5 m，`sign.max_confirm_incidence_deg` = 60°，`sign.max_far_attempts` = 4），其余参数不变；为牌子停车的时间不再计入停滞计时。第二次冻结的 `df89566` 已被取代：它对 2.5 m 以外的牌子一律不确认，按 D 的 8 局记录回放会丢掉 32 次登记中的 10 次。用 `ab5b10d`、`df89566` 跑的局各自单独作为一个批次，不和新版本的局混在一起统计。
2. **Baseline 和 Proposed 的启动命令只差 `--strategy` 这一个参数。** 我对比了最近 5 局（固定版本冒烟 1 局，以及 12-01 S1 回归的 branch、blocked 各 2 局）的 `run_context.json`。109 个任务参数里，不同的只有：`strategy`、只有 Proposed 才读取的 6 个 `proposed.*`、`scene`、`run_id`，以及 12-01 由入口传入的 `slam_params_file`。其余全部相同。
3. **参数已冻结（`25c3d6f`）。** 批量实验期间不要改。如果必须改，前后结果分批记录，不能混在一起比较。

## 1. 启动命令

在克隆根目录运行。两种策略各一条，只有 `--strategy`、`--run-id`、`--domain` 不同：

```bash
bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation \
  --scene loop --strategy baseline --detector continuous --record-slam-inputs \
  --run-id d_loop_baseline_01 --domain 211 --log-root /path/to/d_runs

bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation \
  --scene loop --strategy proposed --detector continuous --record-slam-inputs \
  --run-id d_loop_proposed_01 --domain 212 --log-root /path/to/d_runs
```

**选项说明：**

| 选项 | 要求 | 说明 |
|---|---|---|
| `--test search --motion-validation` | 必须 | 完整找牌任务。`--motion-validation` 只改变测试入口的通过判定，并额外记录运动样本，不改变任务行为 |
| `--detector continuous` | 必须 | A 的连续检测器 `18ed6ef` |
| `--scene` | 必须 | `branch`、`loop` 或 `blocked` |
| `--strategy` | 必须 | `baseline` 或 `proposed`，这是两组之间唯一的区别 |
| `--run-id`、`--domain` | 每局都要新的 | 同名 run-id 会被拒绝；domain 重复时，上一局残留进程的消息可能串进新的一局 |
| `--record-slam-inputs` | 建议保留 | 录 SLAM 输入包（每局 6–17 MiB）。出现 SLAM 跳变或重复登记时，C 需要它来重放分析 |
| `--slam-params-file` | **不要用** | B `60116ee` 的 `slam.yaml` 已经是 S1 |
| `--no-wall-view` | **不要用** | 会关掉两种策略共用的相机墙面补看，结果不能和其他局比较 |
| `--wall-limit` | 一般不改 | 测试入口的墙钟上限，默认 1200 s。实时率低于 0.5 时，任务可能在 600 仿真秒之前被停掉，这时 `test_result.json` 中会出现 `harness_timeout_or_launcher_exit` |

**运行注意：**

- 一次只跑一局。开跑前确认没有残留的 Gazebo/ROS 进程。
- C 跑批次时会先确认 `systemd-timesyncd` 没有运行，并在旁边监测系统时钟。出现回跳就中止这一局，并保留记录。
- 失败的局也要保留，不要用重跑来替换。
- **每局跑完后，用 C 的冻结核对脚本检查一遍。** 确认这一局用的是冻结的代码、参数和运行选项，见 [c_freeze_20261203_v3](../c_freeze_20261203_v3/README_CN.md)（12-03 第三次冻结，取代 [c_freeze_20261203_v2](../c_freeze_20261203_v2/README_CN.md) 和 [c_freeze_20261203](../c_freeze_20261203/README_CN.md)）。结果为 `FAIL` 的局不要并进正式结果。
- **建议（C 的建议，不是已定的规则）：** 同一场景按 Baseline、Proposed、Baseline、Proposed 交替跑，避免一种策略的局集中在同一时段。

**`test_result.json` 的 `status`：**

- 加了 `--motion-validation` 后，满足下面两条就是 `passed`：
  - 最终已验证停稳；
  - 结束原因是“全部登记”“预算到点”或“探索耗尽”之一。
- 所以 blocked 局预算到点也算 `passed`；它按设计有一块牌看不到，不会全部完成。
- 其他结束原因一律为 `failed`，请按第 6 节把材料发给 C。

## 2. Baseline 与 Proposed 的区别

| | Baseline | Proposed |
|---|---|---|
| 前沿选点与评分 | 相同 | 相同 |
| 导航、旋转扫描、激光补扫、相机墙面补看、失败牌重访 | 相同 | 相同 |
| 牌子确认、登记、故障恢复、SLAM 跳变保护 | 相同 | 相同 |
| **驶向普通前沿的途中** | **一直保持原目标**，直到到达、失败或超时 | 满足第 3 节全部条件时，**可以换到另一个普通前沿** |

**现有 pilot 中切换的实际情况（仿真，种子未控制，不能用来判断优劣）：**

- **branch：** 4 局 Proposed 都没有切换。两种策略各 2 局的 pilot 中，“目标已保持满 5 s、且当前目标收益 V 低于阈值”的时刻共 334 个，全部离目标不到 2 m（最远约 1.3 m），都被距离保护挡住了。所以在 branch 上，两种策略实际做的动作一样，结果差异只反映运行之间的随机波动。
- **loop、blocked：** 11 局 Proposed（loop 10 局、blocked 1 局）中有 9 局各切换 1 次。其中 4 次到达新目标，4 次在途中被新牌子打断（属于正常行为），1 次 Nav2 报错 103。

## 3. 换目标规则（只对 Proposed 生效）

按代码执行顺序排列，前一步不满足就不会进入下一步。

| 阶段 | # | 条件（全部满足才继续） | 参数 | 不满足时有无记录 |
|---|---|---|---|---|
| **A. 状态机调用策略** | 1 | 正在 `EXPLORE / NAVIGATING`，没有在等待取消 | — | 无 |
| | 2 | 目标发出已满 5 s，距上次重估至少 1 s | `core.minimum_hold_s` = 5 s<br>`core.reassess_interval_s` = 1 s | 无 |
| **B. 开始计算替代目标** | 3 | 当前目标是普通前沿，不是补扫、重访或墙面补看 | — | 无 |
| | 4 | 当前目标不是上一次切换换来的（不能连续换） | — | 无 |
| | 5 | 本局有效切换次数少于上限 | `proposed.max_switches` = 3 | 无 |
| | 6 | 机器人到当前目标的直线距离 ≥ 2 m | `proposed.min_goal_distance_m` = 2.0 m | **无** |
| | 7 | 当前目标的 V（目标周围 1.5 m 内还能看到的未知面积）低于阈值 | `proposed.threshold_m2` = 0.25 m² | 无 |
| | 8 | 后台没有正在进行的计算；上次失败后已过 5 s，且地图已经更新 | `proposed.retry_interval_s` = 5 s | 计入 `proposed_throttled_by_reason` |
| **C. 寻找替代目标** | 9 | 在同一张地图快照上重算 V，仍低于阈值 | 0.25 m² | `current_gain_at_or_above_threshold` |
| | 10 | 按共享评分从高到低，取第一个合格候选：普通前沿、在安全栅格上可达、离旧目标 ≥ 0.65 m、预期增益 ≥ 0.25 m² | `frontier.visit_radius` = 0.65 m | `no_eligible_frontier` |
| **D. 最终判断** | 11 | 计算结果仍对应同一个目标和同一个导航令牌 | — | `goal_changed` / `nav_token_changed` |
| | 12 | 结果够新：地图最多落后 3 张，结果不超过 3 s | `proposed.max_map_lag` = 3<br>`proposed.result_ttl_s` = 3 s | `map_lag` / `expired` |
| | 13 | 此刻重新检查第 3–6 步，仍然满足 | 同上 | `near_goal` 等 |
| **E. 执行切换** | 14 | 取消旧目标；确认取消并验证停稳后才发新目标，这时才算 1 次有效切换 | — | `switch_applied` |
| | 15 | 被放弃的旧目标冷却 30 s，不算失败访问 | `frontier.cooldown_s` = 30 s | — |

- 第 9–14 步的结果计入 `summary.json` 的 `proposed_alternatives_by_reason`。
- **第 1–7 步不满足时不留任何记录。** 所以如果 summary 里切换相关的统计全是 0，并不说明哪里坏了；branch 上通常就是这样。要知道是被哪一步挡住的，C 需要用 `05_validation/results/pilot_20261130/analyse_pilot.py` 从日志里重建（需要的文件见第 6 节）。

## 4. 停止规则

### 4.1 任务什么时候结束

计时从“传感器正常、Nav2 生命周期节点全部 ACTIVE、动作服务就绪”那一刻开始，等待启动的时间不算在 600 s 预算里。

| `termination_reason` | 条件 | `completed` | `status` |
|---|---|---|---|
| `all_required_ids_registered` | 场景清单中各类别的牌子都已登记 | true | passed |
| `time_budget` | 用满 600 仿真秒 | false | passed |
| `exploration_exhausted_incomplete` | 选点器答复“没有目标”，之后每 2 s 复查一次，连续 3 次仍没有 | false | passed |
| `persistent_stagnation` | 连续 120 s 没有进展。进展指：到达导航目标、旋转扫描完成、登记被接受。12-03 起（第三版），为牌子停车的时间（等待停稳、转向、确认）不计入这 120 s，`summary.json` 用 `sign_stop_s` 记录这段时间 | false | failed |
| `recovery_limit` | 第 4 次进入故障恢复（每局最多 3 次） | false | failed |
| `recovery_timeout` | 一次恢复超过 20 s 仍未完成 | false | failed |
| `unrecoverable_cancel_failure` | 恢复过程中取消失败或超时 | false | failed |
| `registration_ack_timeout` | 提交登记后 5 s 内没有回执 | false | failed |
| `unrecoverable_fault` | 致命事件：仿真时钟倒退、后台计算出错、动作状态未知、操作员中断（Ctrl-C）等 | false | failed |
| `strategy_exception`、`invalid_strategy_decision` | 策略代码出错 | false | failed |
| `startup_not_ready` | 启动后 90 s 内输入或 Nav2 仍未就绪，任务没有开始 | false | failed |
| `final_stop_unverified` | 以上任一情况结束，但最终停稳没有验证成功 | false | failed |

- `summary.json` 里的 `core_termination_reason` 保留状态机给出的原始原因；`termination_reason` 只在最终停稳未验证时才和它不同。
- `completed` 为 true 需要两个条件同时成立：全部登记，并且最终已验证停稳。

### 4.2 运动的停止（停稳屏障）

- C 的节点**不发布 `/cmd_vel`**，所有运动都通过 Nav2 动作完成。
- 每次需要停下时，先发 STOP 并取消当前动作。只有同时满足下面两条，才开始下一个动作：
  1. 动作已进入终态；
  2. 新鲜的里程计连续 1 s 显示线速度 < 0.02 m/s、角速度 < 0.05 rad/s。采样间隔不超过 0.25 s，数据不超过 1 s 旧。
- 取消要在 5 s 内确认；否则进入故障恢复。如果已经在恢复中，任务直接结束。
- 会触发停下的情况：看到候选牌子、Proposed 换目标、导航超时、扫描超时、进入故障恢复、SLAM 跳变时正在确认牌子，以及任务结束。

### 4.3 同时发生多个事件时的处理顺序

从高到低：预算用完或致命错误 > SLAM 跳变 > 传感器/TF 过期 > 登记结果 > 新候选牌子 > 动作结果 > 策略重估（换目标）。

## 5. 恢复与失败处理

### 5.1 进入故障恢复 `HALT_RECOVER`（消耗恢复次数，每局最多 3 次）

**触发条件：**

- 传感器或 TF 过期：激光 > 2 s、里程计 > 1 s、TF > 2 s、相机 > 2 s、地图 > 10 s，或轮式里程计报 ERROR；
- 取消在 5 s 内没有确认；
- 选点器 10 s 内没有答复。

**过程：** 停下并取消动作 → 等到取消已确认**并且**传感器恢复正常 → 必须在 20 s 内完成 → 回到中断前的位置继续：

| 中断时在做什么 | 恢复后 |
|---|---|
| 导航 | 先检查旧目标是否仍然有效（5 s 内）。有效就继续去，否则重新选点 |
| 旋转扫描 | 在原视点重新扫描 |
| 确认牌子 | 这次确认记 1 次失败，然后继续探索 |
| 转向牌子（确认还没开始） | 不记失败，继续探索 |
| 选点 | 重新选点 |
| SLAM 跳变后的定位保持 | 回到定位保持 |

恢复过程中如果再次出现过期，不增加恢复次数，继续等待。

### 5.2 不进入恢复、不占次数，直接重新选点

| 情况 | 处理 |
|---|---|
| 导航失败（Nav2 拒绝或中止，包括错误码 102、103） | 直接重新选点；失败的目标冷却 30 s |
| 导航超时（60 s） | 先取消并停稳，再重新选点 |
| 旋转扫描被拒绝或中止（如错误码 703 前方碰撞） | 直接重新选点，不在同一视点重复旋转 |
| 旋转扫描超时（20 s） | 先取消并停稳，再重新选点 |
| 墙面补看的起始转向失败或超时 | 放弃这个墙面视点 |

这些情况仍受 120 s 停滞上限和 600 s 预算约束。

### 5.3 SLAM 跳变保护（不占恢复次数）

- **判定：** `map→odom` 在 2 s 内平移 ≥ 0.5 m 或转角 ≥ 5°。
- **正在转向或确认牌子时：** 中止这次确认，不算失败次数；停下进入 `LOCALIZATION_HOLD`。
- **正在导航或扫描时：** 不打断当前动作，但在定位稳定前不接受新的候选牌子。
- **稳定判定：** 连续 3 s 变化 < 0.05 m 且 < 1°；超过 15 s 就取当时的值。之后按测得的变换修正已有牌子的位置，再继续任务。
- **记录：** `summary.json` 中的 `localization_jump_count`、`localization_suspect`、`registrations_crossing_jumps`。

### 5.4 牌子确认与重试

1. **看到候选牌子：** 已登记、正在等回执、处于冷却中的牌子不会触发。12-03 起，离机器人超过 2.5 m 才开始的确认算远处确认（`sign.max_confirm_range_m`），每块牌单独有 4 次（`sign.max_far_attempts`，第三版新增），不占近处的 4 次；远处次数用完后，远处候选不停车、走近后再触发；近处 4 次用完则放弃这块牌。相机偏离牌面法线超过 60° 的候选不触发、不占次数（`sign.max_confirm_incidence_deg`），而是记为待重访，之后去牌子正前方确认。原因见分支 README §4.2。
2. **停稳后转向：** 把相机转向牌子；偏差小于 8° 就不转。转向时补偿 5° 的 Spin 过冲。
3. **确认：** 10 s 窗口内，需要至少 3 张时间戳不同的图像，两两之间三维位置差都小于 0.3 m，然后提交登记（回执时限 5 s）。
4. **失败后：**
   - 同一停靠点偏转 8° 再试 1 次；
   - 之后继续探索。同一块牌子再次触发，需要距上次失败至少 2 s，并且机器人至少移动了 0.2 m；
   - 为牌子停车的时间不计入 120 s 停滞计时（第三版）。原因：一块难确认的牌子最多要停 8 次（近处 4 次、远处 4 次），每次约 10 s；12-03 重跑的一局 blocked 里，一块 ELECTRIC 连续失败 6 次，占了 120 s 中的 69 s，任务在 283 s 被判为停滞结束；
   - 每块牌子每局最多 4 次确认机会（远处另有 4 次，见第 1 条）。近处次数用完后这块牌子本局放弃，`summary.json` 里会出现在 `missing_ids` / `missing_class_counts` 中；
   - 每块确认失败的牌子有 1 次换位置重访机会。选点顺序是：普通前沿和激光补扫优先，然后是重访，最后是墙面补看。
   - 12-03 起，重访先去牌子正前方（偏离牌面法线 0°、±20°、±40°，离牌子约 1.3 m 或 1.6 m），找不到单一墙面或到不了时才沿原视线挪动。沿视线的点先放在 2.5 m 以内（离牌子最多 2.25 m，留出 Nav2 的到达误差），都到不了才用更远的点（第三版）。原因见分支 README §4.1。

> 注意：分支 README §4.2 里“确认失败冷却 10 s，第 3 次起 60 s；必须找的牌子永远不会放弃”这句是 11-15 的旧规则，已经不适用。以本节为准。

## 6. 遇到异常时请发给 C 的材料

**发送内容：** 整个 `results/<run_id>/` 目录，加上 `<log-root>/<run_id>/` 目录。后者如果太大，可以先不发 `images/`；`slam_inputs/` 录包在 SLAM 相关问题中需要。另附控制台输出。

| 现象 | 先看哪里 |
|---|---|
| `status` 为 `failed` | `summary.json` 的 `termination_reason`、`core_termination_reason`、`recoveries`、`sweeps_failed`；`transitions.jsonl` |
| Proposed 一直不切换 | `summary.json` 的 `proposed_*` 字段。全是 0 时见第 3 节说明；C 用 `analyse_pilot.py` 重建原因，需要 `results/<run_id>/` 和 `<log-root>/<run_id>/b_telemetry/` |
| 登记数满了，但评分匹配少 | `targets.csv`、`targets.json`；`localization_jump_count`、`registrations_crossing_jumps`；录包 |
| 机器人长时间不动或原地打转 | `nav_goals.jsonl`、`adapter.jsonl`、`events.jsonl` |
| 时钟回跳 | `unrecoverable_fault` 且错误为 `simulation_clock_reversed_restart_required`；同时检查时钟监测记录 |
| 任务在 600 仿真秒前被停掉 | `test_result.json` 的 `harness_timeout_or_launcher_exit`、`elapsed_wall_s`、`launcher_exit`。测试入口停掉任务时，结束原因会显示为 `unrecoverable_fault`（操作员中断） |

**已知现象，不算异常：**

- Gazebo 在停稳后收到 SIGINT，以 −11 退出；
- 日志里出现规划器的 `worldToMap failed` 和控制器的 `Failed to make progress`；
- blocked 每局都会预算到点；
- branch 上 Proposed 不切换。

## 7. 参数总表（固定版本实际生效值）

- **来源：** [mission.yaml](../../../03_src/ros/g13_mission/config/mission.yaml) 加上代码默认值。
- **记录位置：** 每局会把全部参数写进 `results/<run_id>/run_context.json` 的 `parameters` 字段，可以逐局核对。`25c3d6f` 起共 112 个（`df89566` 新增 2 个确认门限参数，`25c3d6f` 再新增远处确认次数）。
- **状态：** 已冻结（`25c3d6f`，见 [c_freeze_20261203_v3](../c_freeze_20261203_v3/README_CN.md)）。

| 类别 | 参数 | 值 |
|---|---|---|
| 任务 | `core.mission_budget_s` | 600 s |
| | `core.navigation_timeout_s` / `core.sweep_timeout_s` / `core.turn_timeout_s` | 60 s / 20 s / 12 s |
| | `core.confirmation_timeout_s` / `core.confirmation_retries` | 10 s / 1 次 |
| | `core.cancel_timeout_s` / `core.selection_timeout_s` / `core.registration_timeout_s` / `core.goal_validation_timeout_s` | 5 s / 10 s / 5 s / 5 s |
| | `core.recovery_limit` / `core.recovery_timeout_s` | 3 次 / 20 s |
| | `core.stagnation_timeout_s` | 120 s |
| | `core.no_goal_rechecks` / `core.no_goal_recheck_interval_s` | 3 次 / 2 s |
| | `core.minimum_hold_s` / `core.reassess_interval_s` | 5 s / 1 s |
| Proposed | `proposed.threshold_m2` | 0.25 m² |
| | `proposed.min_goal_distance_m` | 2.0 m |
| | `proposed.max_switches` | 3 |
| | `proposed.result_ttl_s` / `proposed.max_map_lag` / `proposed.retry_interval_s` | 3 s / 3 张 / 5 s |
| 牌子 | `min_valid_detections` / `confirmation_spread_m` | 3 帧 / 0.3 m |
| | `association_radius_m` / `association_hold_s` | 0.5 m / 2 s |
| | `sign.max_attempts` / `sign.cooldown_s` / `sign.movement_m` | 4 次 / 2 s / 0.2 m |
| | `sign.max_confirm_range_m` / `sign.max_confirm_incidence_deg`（`df89566` 新增） | 2.5 m / 60° |
| | `sign.max_far_attempts`（`25c3d6f` 新增，2.5 m 以外开始的确认单独计次） | 4 |
| | `sign.turn_threshold_deg` / `sign.retry_offset_deg` / `motion.spin_overshoot_deg` | 8° / 8° / 5° |
| 健康与停稳 | `scan_stale_s` / `odom_stale_s` / `tf_stale_s` / `camera_stale_s` / `map_stale_s` | 2 / 1 / 2 / 2 / 10 s |
| | `stop_dwell_s` / `stop_max_gap_s` | 1 s / 0.25 s（阈值 0.02 m/s、0.05 rad/s） |
| | `startup_timeout_s` | 90 s |
| 前沿 | `frontier.clearance` / `frontier.gain_radius` / `frontier.minimum_gain_m2` | 0.23 m / 1.5 m / 0.12 m² |
| | `frontier.visit_radius` / `frontier.cooldown_s` | 0.65 m / 30 s |
| 墙面补看 | `wall.enabled` / `wall.max_viewpoints` / `wall.min_gain_m` | true / 40 / 0.4 m |
| SLAM 跳变 | `slam.guard_enabled` | true |
| | `slam.jump_window_s` / `slam.jump_translation_m` / `slam.jump_yaw_deg` | 2 s / 0.5 m / 5° |
| | `slam.settle_s` / `slam.settle_translation_m` / `slam.settle_yaw_deg` / `slam.settle_timeout_s` | 3 s / 0.05 m / 1° / 15 s |

## 8. 评估规则（2026-12-03 小组确认，正式实验期间冻结）

### 8.1 主结果怎么报

- 主结果表里并列三项：
  1. 位置误差 ≤ **10 cm** 的匹配数（主要门槛）；
  2. 位置误差 ≤ **25 cm** 的匹配数；
  3. **运行时登记数**，即 `summary.json` 的 `registered_ids` 数量，单独一列。
- 报告里把 1 和 2 写成“类别和位置都达标的数量”，**不能直接说成找到了几块**。
- 未匹配的登记也要保留并列出，在评分结果中对应 `unmatched_prediction_ids`。
- 这两个容差在 B 的评分器里同时是配对门槛：超出容差的登记记为误报，对应的真值牌记为漏检。距离按三维计算。

### 8.2 冻结的内容

以下内容一起冻结，两种策略完全相同：

| 项目 | 冻结值 |
|---|---|
| 评分器 | B `60116ee` 的 `scripts/evaluate_targets.py`（核心是 `g13_localization/evaluation.py`） |
| 配对模式 | `class_position`：同类别，一对一，先让匹配数最多，再让总距离最小 |
| 容差 | 0.10 m（主要）和 0.25 m（并列），分别各跑一次评分器 |
| 对齐文件 | `world_from_map` 由出生位姿和 TF 固定：branch 为 x = −2.0，loop / blocked 为 x = −4.5；y = 0，yaw = 0，z = 0.01。**不根据检测结果拟合，也不补偏移** |
| 真值参考点 | 牌面中心，见 8.3 |
| blocked 分母 | 6 块；另外单独统计可观测的 5 块 |

- 对齐文件由评估方制作和校验。
- C 这边冻结的代码、任务参数和运行选项，以及逐局核对脚本，见 [c_freeze_20261203_v3](../c_freeze_20261203_v3/README_CN.md)（`25c3d6f`）。前两次冻结 [c_freeze_20261203](../c_freeze_20261203/README_CN.md)（`ab5b10d`）和 [c_freeze_20261203_v2](../c_freeze_20261203_v2/README_CN.md)（`df89566`）的局各自另算一个批次。
- 建议（C 的建议）：冻结时记下对齐文件和换算后真值文件的 SHA256，每局评分结果都引用这两个哈希。
- 正式实验期间如果必须修改代码，修改前后分批记录，不混在一起统计。

### 8.3 真值参考点

- 原 JSON 的 `position` 是牌模型原点，也就是板子的中心。牌面在它的朝向方向上前移板厚的一半（0.02 m / 2 = 1 cm）。
- 评估统一使用牌面中心：按模型 `yaw` 换算这 1 cm，生成新的真值文件。**原 JSON 保留不改。**
- **blocked 的真值文件要用 `underground_loop_signs.json`。** D 说明里写的 `underground_blocked.json` 只记录了三个新增障碍物，没有牌子；把它交给评分器会直接报错。我核对过，blocked 世界文件里的 6 块牌，位置和朝向都与 `underground_loop_signs.json` 完全一致。

C 用世界文件独立算出的牌面中心（世界坐标，单位 m）如下，可以和评估方换算出的真值文件互相核对：

| 场景 | 牌 | 牌面中心 (x, y, z) |
|---|---|---|
| branch | `sign_electric` | (3.390, 0.000, 0.34) |
| branch | `sign_valve` | (0.090, 2.300, 0.34) |
| branch | `sign_exit` | (−3.390, 0.000, 0.34) |
| loop / blocked | `loop_sign_exit_00` | (−5.890, 0.000, 0.34) |
| loop / blocked | `loop_sign_exit_01` | (−4.000, −3.390, 0.34) |
| loop / blocked | `loop_sign_valve_02` | (0.000, 5.090, 0.34) |
| loop / blocked | `loop_sign_valve_03` | (−0.400, 1.610, 0.34) |
| loop / blocked | `loop_sign_electric_04` | (2.500, −4.890, 0.34) |
| loop / blocked | `loop_sign_electric_05` | (5.890, 0.000, 0.34) |

### 8.4 历史粗算：只用来说明门槛的敏感性

- **算法：** 用出生点做临时对齐，计算到最近同类真值牌的三维距离；不是一对一配对，真值也没有换算到牌面。排除了已知发生过 SLAM 跳变的 2 局。大多数局用的是旧检测器。
- **结果：**
  - 全部 28 局共 115 条登记：误差中位数 3.8 cm，最大 22.3 cm；≤ 10 cm 的占 83%，≤ 25 cm 的占 100%。
  - 其中使用 S1 SLAM 的 9 局共 36 条登记：≤ 10 cm 的占 86%，≤ 25 cm 的占 100%。
- 落在 10–25 cm 之间的登记几乎都在 loop 上，大多是 ELECTRIC。
- **这些数字不进入正式结果。** 正式结果按 8.2 的统一一对一评分重新计算。
