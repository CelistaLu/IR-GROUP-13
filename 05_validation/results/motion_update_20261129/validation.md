# C 部分运动与墙面补看验证，2026-11-29

**离线估算触发了 600 秒停止条件。** 五条轨迹中，四条的任务时间在计入余量前就超过预算，包括时钟修复后的两条 branch 轨迹。本轮到此暂停在线阶段。branch、loop 均未启动新仿真，在线运行次数和在线失败次数均为零。下面的时长、墙长和牌子数来自历史日志回放。

## 分阶段验证

| 源码版本 | 状态机及牌子几何 | Frontier 及观察点 | 登记 | ROS 适配与测试脚本 | 合计 |
|---|---:|---:|---:|---:|---:|
| 改动前 | 69 | 41 | 16 | 46 | 172/172 |
| 仅改动 1–4 | 86 | 45 | 16 | 51 | 198/198 |
| 包含改动 5 | 91 | 55 | 16 | 60 | 222/222 |

三组正式记录均在 WSL/Jazzy 环境直接加载 C 的源码，使用真实 ROS 消息类型和模拟动作回执，零跳过。第一次基线命令受 Windows/WSL 引号影响，发现目录有误，产生 7 个导入错误。在任何源码编辑前，明确指定四个发现目录后复现了 172/172。两次基线输出均保留。[初次发现失败](baseline.log) · [正式基线](baseline_source.log) · [改动 1–4](phase14_01.log) · [最终单测](phase5_node_02.log)

## 运动改动和实现选择

- 公共状态机就绪后在出生点扫一圈。开局或普通视点被牌子打断后完整重扫。扫描失败直接选点，扫描超时先取消并验证停稳。扫描期限为 20 秒。
- C 测试启动脚本为每次运行复制 B 的仿真目录，在副本的 `behavior_server` 下将 `max_rotational_vel` 改为 0.5 rad/s，保留 `min_rotational_vel=0.4`。单测逐文件检查复制内容。**团队正式启动流程同步此转速，需要 A、B 同意。** 此次范围是 Spin 动作，日常导航控制器有自己的角速度参数。
- 转向使用 B 的触发观测 map 坐标、停稳后的 map→base_footprint TF，以及相机平移偏置。节点发送最短相对角，8° 内跳过。成功或动作失败后通过动作终态及新鲜里程计停稳屏障，再开始完整的 10 秒确认窗口。证据仍必须来自窗口内拍摄的不同帧。未获取消确认时进入原恢复流程。
- 我的实现选择是按实际开始确认窗口计次。独立记录类别、估计位置、失败时机器人位姿、次数和复查状态。默认每块牌子每次运行最多 4 次，每次停靠最多加一次 8° 偏转。用竖直牌面在未知偏航下可能占据的轮廓，保守检查水平和垂直视场。重新触发同时要求平移 0.2 m 和等待 2 秒。无坐标的可信 ID 可以确认，按可信 ID 计次。按类别与位置关联的模式要求有效坐标。
- 复查首选沿原观察线向牌靠近 0.2 m，过近时退后。把相机偏移计入最小距离；位移点和原位后备均须满足安全栅格连通、至少 1 m 距离及 Nav2 路径检查。原位换角、复查和补墙均受任务总预算和停滞期限约束。
- **墙面补看是 proposal 方法部分之外的扩展，放在 Baseline 和未来 Proposed 共用的状态机与节点。** 补墙读取在线占据栅格，以位置与朝向自由区的法线区分墙的两侧。真实的在线标记路径使用唯一新鲜图像及其曝光时间的 TF。目标按新可见墙长除以 1 加 0.5 倍栅格路程排序。每段局部墙面最多尝试 2 次，每个观察位姿只试一次，全程最多 40 点。导航发送弧起始朝向，到达后扫 +40°；被打断时先恢复起始朝向。开关为 ROS 参数 `wall.enabled`，默认开启，设为 `false` 后仍保留改动 1–4 的复查。
- 顺序为普通前沿及现有激光补扫、待复查项、墙面观察点。墙面剩余价值以米存入目标数据，ROS 日志和摘要区分发出、到达、拒绝及原因、墙面总长、已看、放弃和剩余。测试覆盖连续多个规划拒绝、补墙期间新增复查、恢复目标、关闭开关及激光历史隔离。为保留旧 search 的全清单验收口径，测试脚本新增 `--motion-validation` 供本轮运动验收。

## 离线估算与真值评估

| 历史运行 | 墙面总长 / 原轨迹看过 m | 可安排观察点 | 额外栅格路程 m | 单列补墙耗时 s | 任务预计 s | 加 60 s 余量 | 理想执行后仍未看 m¹ | 原轨迹合格牌子 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cp_branch_01 | 31.27 / 10.64 | 40 | 56.00 | 308 | 522 | 582 | 1.30 | 2/3 |
| cp_loop_01 | 61.89 / 8.49 | 40 | 68.00 | 369 | 652 | 712 | 8.76 | 0/6 |
| cp_loop_02 | 61.19 / 7.24 | 40 | 80.65 | 490 | 763 | 823 | 9.92 | 0/6 |
| tf_clockfix_01 | 31.91 / 11.91 | 38 | 73.75 | 435 | 699 | 759 | 0.99 | 1/3 |
| tf_clockfix_02 | 30.80 / 8.38 | 35 | 65.10 | 382 | 638 | 698 | 1.03 | 1/3 |

¹ 未看含已放弃。五条轨迹预计放弃长度依次为 0.20、0.25、0.25、0.10、0.15 m。三条 cp 轨迹触及 40 点上限。时钟修复后的两条以可用候选耗尽收尾。观察点数表示模型可安排的点数。

对每条轨迹使用该次最终 SLAM 栅格、有效 B map 位姿、C 的任务时间窗和相机健康记录。按 C 的约 5 Hz 任务节拍回放，用 B 的带曝光时间诊断帧约束相机新鲜度；历史诊断只保存了部分相机帧。另只用可核实的曝光采样重算，五次依次为 215、287、281、230、219 帧，已看墙长分别为 9.95、7.75、6.55、11.18、7.93 m，得到相同的合格牌子数。历史每帧的精确在线曝光 TF 和当时的栅格版本无法完整重建。

判定采用偏移后的相机光轴深度 1.0–1.4 m，水平 ±18°，表面法线夹角 ≤50°，并检查栅格视线遮挡。真值牌面中心和法线经历史固定出生点变换后仅用于离线评分。三次 cp 运行按“每次运行里的每块牌子”共 2/15 有合格视角，均来自 branch 的 ELECTRIC、VALVE。两次时钟修复运行各只有 ELECTRIC 合格。三次 cp 均受过时钟回跳与 TF 问题干扰，样本量小、种子未控制。几何合格和识别成功是两个独立指标。

耗时模型采用每次历史任务的实际总时长，按 B 轮式里程计积分补计原扫描降速，并加入开局整圈。27 段成功导航给出的分运行有效平移速度为 0.225–0.278 m/s。小弧按 40° / 0.5 rad/s，另计历史导航单点低速停留 0.14–1.22 秒、扫描固定开销 0.34–0.44 秒和选点开销 0.68–0.78 秒。按贪心顺序从上一目标重算安全栅格路程，假设规划成功且到达理想起始位姿。预测只在目的地小弧上增加已看墙长，途中新增覆盖可能减少点数；到位误差、规划拒绝、相机丢帧和新的检测也会改变结果。

我另列了运动改动带来的情境成本，包括两次约 33° 对准、一次原地重试及一次复查，复查绕行使用两段本次历史成功导航路程中位数。无检测器的两条时钟修复轨迹额外计入两次确认等待。五次该项分别为 45、51、48、75、74 秒。表中最后再留 60 秒独立余量。即使删去整个情境成本和余量，`cp_loop_02` 仍约 715 秒。历史 27 次成功导航到达朝向误差中位数约 12.6°，可影响小弧实际看见的范围。[逐点数据、采样与假设数值](offline_01.json) · [可复现估算脚本](offline_estimate.py)

## 在线验证状态

| 环节 | 本轮结果 |
|---|---|
| branch / loop 的 `live.sh --test search` | 两场均因预算门槛未启动，无新 run ID、无失败运行 |
| Windows 时钟门槛、`rebuild.sh`、安装逐文件 SHA256 核对 | 在线阶段暂停，尚未执行；当前测试结果对应源码 |
| 开局完整扫描、打断后重扫、扫描超时、0.5 rad/s 指令及里程计 | 在线未验证。验收工具预设指令数值误差 0.00001 rad/s，轮式里程计误差 0.05 rad/s |
| 停稳后转向偏角 <10°、偏角重试、实体计次、复查、打断后重做小弧 | 在线未验证 |
| 终止原因、verified_stop、TF 导航错误 102、实际墙面计数和墙长、新旧牌子比较 | 在线未验证。此次没有本轮的 spin_actual_params.log 或 summary.json |

## 文件与旧用例

共 16 个源码及测试文件有差异。任务状态机目录涉及 `state_machine.py`、`sign_motion.py`、`test_state_machine.py`、`test_sign_motion.py`。Frontier 目录涉及 `frontier_selector.py`、`revisit.py`、`wall_view.py` 和后二者对应的测试。ROS 包涉及 `node.py`、`support.py`、`run_live_test.py`、`record_motion_samples.py`、`test_action_adapter.py`、`test_identity_workflow.py`、`test_simulation_copy.py`。[改前目录](before/) · [完整源码 diff](source.diff) · [逐文件散列](change_manifest.json)

下表列出原有测试方法中调整过的每一项。`navigate` 公共夹具也显式完成启动扫描，让原有导航用例仍从所需状态开始。

| 原测试名（省略 test_） | 修改原因 |
|---|---|
| candidate_during_selection_requires_idle_cancel_ack | 等开局扫描完成后触发选点中的候选，保留停车断言 |
| retry_cooldown_then_long_cooldown_never_abandons_id | 改名并检验同一实体须平移及短冷却、4 次封顶和同类异位仍可触发，替代原 10/60 秒规则 |
| interrupted_sweep_is_repeated_after_failed_confirmation_and_recovery | 从实体台账检查一次失败，继续检验返回原扫描 |
| registration_rejection_counts_failure | 从实体台账验证登记拒绝及重复回执只计一次 |
| confirmation_timeout_enters_resume | 从实体台账验证确认超时并恢复 |
| late_confirmation_success_is_failure | 从实体台账验证超时的成功回执按失败处理 |
| sensor_loss_during_confirmation_counts_one_failure_on_recovery | 核对台账失败时刻和恢复后只计一次 |
| no_goal_bounded_rechecks_are_incomplete | 完成启动扫描后再测试无目标复选上限 |
| duplicate_no_goal_does_not_consume_recheck_budget | 完成启动扫描后取得真实选点令牌，再验证重复回执 |
| budget_priority_in_every_active_state_and_cancel_phase | 枚举新增 TURNING 和全部活动状态以保留预算优先级 |
| sensor_recovery_from_init_selection_and_resume | 从启动扫描后进入选点，再注入这一阶段的故障 |
| heterogeneous_hashable_ids_including_none | 兼容历史无坐标、含 None 的可信 ID，改查台账 |
| transition_records_include_phase_actions_event_time_reason | 转换历史因开局扫描完成多一条，预期 4→5 |
| many_navigation_failures_do_not_hit_recovery_limit | 先完成开局扫描，再送六次导航失败 |
| navigation_failures_remain_bounded_by_stagnation | 从开局扫描结束开始构造连续导航失败 |
| selection_timeout_is_bounded_by_recovery | 等进入选点后再触发选点超时 |
| repeated_blocked_sweeps_never_reach_recovery_limit | 先完成开局扫描，再验证原普通视点反复被拒 |
| failed_sweep_does_not_count_as_progress | 进入普通视点再模拟失败扫描，验证停滞判断 |
| class_counts_complete_with_only_generated_csv_ids | 先完成首圈，保留多实例登记及 CSV 身份断言 |
| noisy_first_sighting_costs_one_attempt_not_a_slot | 加入坐标事件及停稳过程，验证失败后名额可释放给异位同类牌 |
| core_slot_busy_tracks_candidate_cooldown_and_receipt | 改名并验证转向、制动、重试和登记回执期间占用，结束后释放 |

本次校验的 91 个受保护文件覆盖 A/B 相关源码与配置、C 的激光补扫及进度文档，散列一致。本报告单独保存本轮验证结果。
