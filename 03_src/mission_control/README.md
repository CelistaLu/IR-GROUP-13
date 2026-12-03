# mission_control：纯 Python 任务状态机

本目录实现确定性的 `事件 → 新状态、动作列表、转换记录` 核心。ROS 2 节点负责执行动作并持久化结果。核心测试使用模拟事件，在线验证使用 Gazebo 仿真（simulation）。

基线策略（Baseline）和途中重估策略（Proposed）共用 `MissionMachine`。策略入口是正常导航期间的 `strategy.reassess(context)`。

## 第四版的牌子确认与登记

确认窗口（confirmation window）开始时，按机器人基座与牌子估计位置的水平距离分组。近处上限为 2.5 m，牌面入射角上限为 60°。每块牌子各有 4 次近处机会和 4 次远处失败额度。

| 时机 | 状态机与节点的处理 |
| --- | --- |
| 远处首次确认成功 | 暂存（provisional）该牌的位置、证据与确认时间。保留近处机会，屏蔽后续远处确认，安排近处重访（revisit）。 |
| 选择暂存牌的重访点 | 优先尝试牌面正前方。候选点到牌子至多 2.25 m，给导航（Nav2）的到达误差留出 0.25 m。近点不可达时保留远处证据。 |
| 停稳后开始确认前 | 按停稳时的位姿重新判断距离。近处触发的牌子停稳时已超过 2.5 m，且远处额度已用完或已有暂存时，放弃这次确认、不消耗次数，恢复原任务（转换原因 `confirmation_range_unavailable`）。第三版把这种情况算作一次近处尝试。 |
| 到达重访点 | 节点同样检查 60° 入射角，超过则不开始确认（`revisit_arrival`，原因 `sign_too_oblique`）。第三版到达重访点时不检查角度。 |
| 近处确认成功 | 用近处证据提交登记。回执接受后丢弃该牌的暂存证据。 |
| 任务结束 | 结束条件只看已接受的登记。前沿和重访耗尽时沿用探索耗尽原因。预算、停滞、故障等其他出口也在写结果前将剩余暂存证据兜底登记（fallback），保留原结束原因。 |

`targets.json` 中的 `confirm_source` 为 `near` 或 `far_fallback`，`confirm_distance_m` 为确认窗口开始时的水平距离。`first_confirmed_at` 记录该条证据确认的仿真时刻。摘要（summary）用 `provisional_count`、`provisional_ids` 统计曾经暂存的牌，用 `far_fallback_count`、`far_fallback_ids` 统计实际兜底登记的牌。

`START_CONFIRM.attempt` 沿用近处已用次数。还没有近处尝试时，远处窗口的 `attempt` 显示 0。识别远处窗口和读取远处次数时请看 `far`、`far_attempts`。

## 文件与测试

| 文件 | 用途 |
| --- | --- |
| `state_machine.py` | 状态、事件、动作、集中配置、状态机与转换记录 |
| `strategies.py` | `Goal`、策略上下文、`Decision`、策略协议与 Baseline |
| `test_state_machine.py` | `unittest` 模拟事件测试，含假策略 |

在项目根目录运行，无第三方依赖：

```powershell
python -B -m unittest discover -s 03_src/mission_control -p "test_*.py" -v
```

也可以在本目录运行 `python -B -m unittest -v`。`-B` 禁止生成字节码缓存。测试输出中的数量与结果才是实际执行证据。

## 接口与时钟

```python
from state_machine import MissionMachine, Event, EventKind, ActionKind
from strategies import Goal

machine = MissionMachine(required_ids=[7, "valve-A"], start_time=0.0)
step = machine.dispatch(Event(EventKind.SYSTEM_READY, at=0.1))
request = next(a for a in step.actions if a.kind == ActionKind.SELECT_GOAL)

# 外部 Frontier 选择结果；目标内容对核心是不透明的数据。
step = machine.dispatch(Event(
    EventKind.GOAL_SELECTED, at=0.2, token=request.token,
    data={"goal": Goal("frontier-P", {"x": 1.0, "y": 2.0})},
))
assert step.state.value == "EXPLORE"
assert step.phase.value == "NAVIGATING"
# 外部执行器此时才执行 step.actions 中的 SEND_NAV。
```

- `dispatch(event)` 处理一个事件；`dispatch_many(events)` 处理同一时间戳的一批事件。外部必须等整批处理完成后再执行返回的动作，不能边处理边发送机器人指令。
- `Step` 返回 `state`、`phase`、`actions` 和 `records`，均为值对象/元组；机器本身保存运行状态与 `history`。调用方应把事件/动作的 `data` 当作只读数据，不再修改已提交的对象。
- `Event.at` 与 `start_time` 使用同一时间基准的秒数，由外部传入；必须非负、有限、单调不减。同一批必须同一时间戳。核心不读墙钟或 ROS 时钟。
- 外部需要持续投递 `TICK`；没有事件，纯核心不会自行触发定时器。总预算在每次输入时检查；其他定时器由 tick 驱动，取消、确认、导航到达、选点、目标有效性和恢复回执另检查自己的到期边界。到期采用 `now >= deadline`。
- ID 只要求可哈希与相等比较，不排序、不强转整数；支持混合整数、字符串、元组等。所需 ID 列表必须非空且唯一；本核心面向目标搜索任务，不用空列表表示纯探索成功。
- 各次选点、导航、取消、扫描、确认、有效性检查及登记提交都有新的整数 `token`。相应回执必须带回原 token；旧 token 的回执不影响新操作。

## 状态

| 状态 | 含义 |
| --- | --- |
| `INIT` | 等待外部报告系统就绪 |
| `EXPLORE / SELECTING` | 请求选点，或等待无候选后的下次有限复查 |
| `EXPLORE / NAVIGATING` | 当前导航目标执行中；唯一允许调用策略的位置 |
| `EXPLORE / WAIT_CANCEL` | 因候选确认或策略切换等待取消完成 |
| `VIEWPOINT_SWEEP` | 到达后的有界扫描；发现候选后可在本状态等待取消 |
| `CONFIRM` | 取消已确认后开始的有界确认 |
| `RESUME` | 等待外部判断被暂停的目标是否有效 |
| `HALT_RECOVER` | 停止、确认取消、等待健康恢复，必要时验证旧目标 |
| `COMPLETED` | 所有所需 ID 获得外部登记确认，运行时完成 |
| `TERMINATED` | 预算、探索耗尽、停滞或故障导致未完成结束 |

`phase` 仅在 EXPLORE 有值。等待取消不是额外的顶层状态，具体用途保存在内部。终态吸收之后的一切事件，返回空动作，不重复保存或改变状态。

## 输入事件

除说明外，事件不需要 `data`。带回执的事件必须有匹配 token。

| 事件 | token / data | 含义 |
| --- | --- | --- |
| `SYSTEM_READY` | 无 | 系统就绪 |
| `GOAL_SELECTED` | 选点 token；`goal: Goal` | 外部已选出有效导航目标 |
| `NO_GOAL` | 选点 token | 本次复查没有可用目标 |
| `NAV_ARRIVED / NAV_FAILED / NAV_TIMEOUT` | 导航 token | 当前导航结果 |
| `CANCEL_ACK / CANCEL_FAILED` | 取消 token | 取消完成或无法确认取消 |
| `SWEEP_DONE` | 扫描 token | 扫描完成 |
| `SWEEP_FAILED` | 扫描 token；可带 `status, error` | 旋转动作已结束但未完成（被拒绝或中止，例如 Nav2 Spin 703 前方碰撞） |
| `CANDIDATE` | `target_id` | 外部发现所需标志候选 |
| `CONFIRM_SUCCEEDED` | 确认 token；可带 `evidence` | 外部完成确认，证据原样传给登记执行器 |
| `CONFIRM_FAILED / CONFIRM_TIMEOUT` | 确认 token | 确认失败或超时 |
| `SENSOR_STALE / SENSOR_RECOVERED` | 无 | 传感器/TF 失效或外部报告可继续恢复 |
| `BUDGET_EXHAUSTED / FATAL` | 无 | 预算用尽或不可恢复故障 |
| `TICK` | 可带策略所需在线上下文 `data` | 检查时限、复查、允许时调用策略 |
| `REGISTRATION_RESULT` | 登记 token；`accepted: bool` | **新增的登记回执**，防止把确认成功当成登记成功 |
| `REGISTERED_IDS` | `ids: 可迭代 ID 集合` | **新增的可信登记快照**，只累计其中的所需 ID |
| `GOAL_VALIDATED` | 有效性检查 token；`valid: bool` | **新增的外部目标有效性回执** |

`REGISTERED_IDS` 由登记模块适配器提供，不能由检测消息或真值生成。它是累计事实，不撤销已接受登记。未知登记 token 不计数，重复回执不重复累计。

## 输出动作

| 动作 | 内容 / 外部责任 |
| --- | --- |
| `SELECT_GOAL` | 调用共用 Frontier 选择器，返回该 token 对应的目标或无目标事件；导航失败/超时后的选点附带 `failed_goal`，供适配器暂缓该目标 |
| `SEND_NAV` | `goal`；导航结果使用此动作的 token |
| `CANCEL_NAV` | `nav_token`，可能为 None；停止原导航/扫描后回复取消动作 token |
| `START_SWEEP` | `goal, deadline`；执行共用有界扫描 |
| `START_CONFIRM` | 执行有界确认，记录近处次数、远处标记与远处次数 |
| `STORE_PROVISIONAL` / `DISCARD_PROVISIONAL` | 暂存远处证据，或在近处登记被接受后释放该证据 |
| `SUBMIT_REGISTRATION` | 用近处证据或结束时的备用证据提交登记 |
| `VALIDATE_GOAL` | `goal`；请求外部根据当前在线条件返回有效性 |
| `STOP` | 停止机器人，并停止扫描/确认中的运动 |
| `SAVE_RESULT` | `completed, reason, registered_ids, missing_ids`；外部持久化 |

**取消回执是动作交接的屏障。** 执行器必须确保旧操作不会继续控制机器人后才回报 `CANCEL_ACK`；仅“发出了取消请求”不够。没有活动导航时也应完成幂等停止并回复该取消请求，以覆盖选点和扫描时发现候选的情况。核心不执行实际停止，不能据发出 STOP 声称物理机器人已停。

## 主要转换表

| 原状态 / 条件 | 事件 | 新状态与动作 |
| --- | --- | --- |
| INIT | 系统就绪 | EXPLORE/SELECTING；请求选点 |
| SELECTING | 选出目标 | NAVIGATING；发送导航 |
| SELECTING | 无目标，尚有复查次数 | 保持；到复查时间后请求选点 |
| SELECTING | 初次检查及有限复查均无目标 | TERMINATED；`exploration_exhausted_incomplete` |
| NAVIGATING | 到达 | VIEWPOINT_SWEEP；开始扫描 |
| VIEWPOINT_SWEEP | 扫描完成（含超过期限后才到的完成） | EXPLORE/SELECTING；请求选点 |
| VIEWPOINT_SWEEP | 扫描失败 | EXPLORE/SELECTING；请求选点，不重试本视点扫描，不进入恢复 |
| VIEWPOINT_SWEEP | 扫描超时 | STOP、取消；回执后 EXPLORE/SELECTING。回执未确认才进入恢复 |
| EXPLORE 或 VIEWPOINT_SWEEP | 新的可确认候选 | 保存目标、STOP、取消；等待回执 |
| 等待候选取消 | 取消已确认 | CONFIRM；此时才开始确认计时 |
| 等待取消 | 取消失败/到期 | HALT_RECOVER；STOP、重新建立取消屏障 |
| CONFIRM | 确认成功 | 近处提交登记，远处暂存并排入重访。之后恢复原任务 |
| CONFIRM | 失败/超时 | 计失败和冷却；RESUME；请求有效性 |
| CONFIRM，候选是在扫描中发现的 | 成功/失败/超时 | 不经 RESUME、不请求有效性；STOP 后在原视点重新开始一次有界扫描 |
| NAVIGATING | 导航失败，或到达晚于导航时限 | EXPLORE/SELECTING；直接请求选点（附 `failed_goal`），不进入恢复 |
| NAVIGATING | 导航超时（事件或 tick 到期） | WAIT_CANCEL；STOP、取消旧导航；取消确认后请求选点，不进入恢复 |
| RESUME | 旧目标有效 | EXPLORE/NAVIGATING；发送新的导航请求 |
| RESUME | 旧目标无效/验证超时 | EXPLORE/SELECTING；请求选点 |
| RESUME，无保存目标 | tick | EXPLORE/SELECTING；请求选点 |
| NAVIGATING，达到保持时间和重估间隔 | tick，策略保持 | 继续导航 |
| 同上 | tick，策略换目标 | WAIT_CANCEL；STOP、取消旧目标；确认取消后才发送新目标 |
| 活动状态 | 传感器/TF 过期 | HALT_RECOVER；保存来源状态、STOP、取消 |
| HALT_RECOVER | 取消完成且健康恢复 | 恢复来源；导航目标还需外部有效性检查 |
| 来源 CONFIRM 的恢复 | 健康恢复且取消完成 | 计一次确认失败；RESUME，不继续旧确认 |
| 来源扫描的恢复 | 同上 | 重新开始一次有界扫描 |
| 任意非终态 | 所有所需 ID 登记确认 | COMPLETED；STOP、保存成功结果 |
| 任意非终态 | 预算用尽/不可恢复故障 | TERMINATED；STOP、保存未完成结果 |
| 任意终态 | 任意事件 | 保持终态；无新动作 |

导航失败和导航超时属于普通探索结果：不进入 HALT_RECOVER，不占用 `recovery_limit`，也不需要 `SENSOR_RECOVERED`；失败目标不会被隐式重试。连续失败仍受停滞计时与总预算约束。导航超时的取消若未确认，才进入恢复，恢复后经 RESUME 重新选点。扫描失败和扫描超时同样属于普通探索结果，不进入恢复、不重试本视点（2026-11-26 修改，见约定 9）；选点接口超时仍进入有限恢复。传感器失效前仍在正常执行的目标需外部验证后才能恢复。重复 SENSOR_STALE 不增加同一恢复周期的计数，也不延长恢复期限。

## 同时事件的优先级

`dispatch_many` 稳定排序：

1. 预算用尽 / 不可恢复故障。
2. 传感器或 TF 过期。
3. 登记事实更新后，全部所需 ID 已登记。
4. 新候选。
5. 导航等操作回执、就绪、恢复、有效性回执。
6. tick 中的换目标评估。

同优先级保持调用方输入顺序。处理了高优先级控制事件后，本批低优先级控制事件不再执行，并记录 `suppressed_by_higher_priority`。例如候选和导航到达同时出现，先取消并等待确认；不会同时启动扫描。忽略重复候选、旧 token 等无效事件不会压制其他事件。

两个特例明确处理：

- **只登记了部分 ID** 不会压掉同批导航到达等事件；只有“全部登记”才结束任务。
- **传感器过期与登记成功同时出现**：本批先 HALT_RECOVER，但保留登记事实；下一次输入重新检查完成条件。若下一批仍有 SENSOR_STALE，仍先处理传感器失效。预算/不可恢复故障与登记完成同批时，以未完成终止，不在终态补改结果。

独立连续调用 `dispatch` 不能预知后一个事件；真正同时的事件必须由外部组成一批。被压制的控制事件不内部排队重放，新的取消/验证请求会产生新的回执，防止旧结果驱动已改变的任务。

## 配置默认值

状态机时限在不可变的 `Config` 中。节点用 `sign.*` 配置牌子的视角和重试次数，两种策略共用下表的参数值。每局实际生效的参数保存在 `run_context.json`。

| 字段 | 默认值 | 含义 |
| --- | --- | --- |
| `mission_budget_s` | 600 | 从 start_time 开始的总预算 |
| `navigation_timeout_s` | 60 | 每次导航请求时限 |
| `cancel_timeout_s` | 5 | 取消完成等待时限 |
| `sweep_timeout_s` | 20 | 每次扫描上限 |
| `confirmation_timeout_s` | 10 | 从取消完成后开始的确认上限 |
| `confirmation_retries` | 1 | 一次停车中首次失败后可尝试的额外窗口数 |
| `sign.cooldown_s` / `sign.movement_m` | 2 s / 0.2 m | 失败后重新触发所需的间隔和移动距离 |
| `sign.max_attempts` / `sign.max_far_attempts` | 4 / 4 | 每块牌子的近处次数和独立的远处失败额度 |
| `sign.max_confirm_range_m` / `sign.max_confirm_incidence_deg` | 2.5 m / 60° | 近处边界和已知牌面法线时的最大入射角 |
| `recovery_limit` | 3 | 全程最多允许进入的恢复周期数；普通导航失败/超时不计入 |
| `recovery_timeout_s` | 20 | 每个恢复周期总时限 |
| `goal_validation_timeout_s` | 5 | 等待旧目标有效性上限 |
| `registration_timeout_s` | 5 | 等待登记回执上限 |
| `selection_timeout_s` | 10 | 等待一次选点结果上限 |
| `no_goal_rechecks` | 3 | 初次 NO_GOAL 后额外复查数，共最多 4 次无目标 |
| `no_goal_recheck_interval_s` | 2 | 无目标后等待复查的间隔 |
| `stagnation_timeout_s` | 120 | 没有任务级进展的上限；为牌子停车的时间不计入（见约定 10） |
| `minimum_hold_s` | 5 | 每次导航开始后允许重估的最早时间 |
| `reassess_interval_s` | 1 | 策略调用的最小间隔 |

成功恢复后保留全程恢复次数。已登记、待登记回执、冷却中、非任务 ID 均不会触发新的确认。近处次数耗尽后停止重试，已有暂存证据可在任务结束时兜底。

这里的“进展”采用保守的任务级定义：系统就绪、导航到达、扫描完成、接受登记回执会更新计时；扫描失败不算进展；切换目标、重试和发送导航不重置停滞计时。为牌子停车的时间（等待停稳、转向、确认）从计时中扣除，见约定 10。核心没有距离或里程进展判断，未来可另行定义进展事件。

## 策略边界

`ReassessmentContext(now, goal, goal_started_at, data)` 只在正常 NAVIGATING 且没有等待取消时生成。CONFIRM、VIEWPOINT_SWEEP、RESUME、INIT、HALT_RECOVER 和 SELECTING 都不调用策略。

`BaselineStrategy.reassess` 永远返回 `Decision.hold()`。其他策略可返回 `Decision.switch(Goal(...))`。目标 ID 与当前相同时视为保持。假策略只用于验证取消交接，不判断信息增益或可达性；未来 Proposed 应在该接口实现计算，外部提供在线数据，两种策略共用 Frontier。策略异常或非法返回会停止并保存故障结果。

恢复旧目标或切换到新目标都会产生新的导航 token，并重新开始保持时间与导航时限。中途切换不会生成 NAV_ARRIVED，不会被核心登记为成功到访；未来 Frontier 适配器应根据事件记录单独处理“取消”，不能伪造成功到访。

## 记录与结束原因

每个非终态输入产生一条 `Transition`：`at, old_state, old_phase, event, new_state, new_phase, actions, reason`。包括 EXPLORE 内部阶段变化和被忽略的回执。批量接口返回该批记录，`machine.history` 保留全部记录。终态后的事件不新增动作或记录。

核心不写日志文件。动作、Goal、ID 和 evidence 可包含调用方自定义对象，未来日志适配器需自行序列化；不能假设所有可哈希 ID 都能直接 JSON 编码。

`SAVE_RESULT.completed=True` 仅表示外部已确认所需 ID 全部登记，不代表位置精度或真实识别正确率通过评估。探索耗尽但 ID 未齐全，一定 `completed=False`。

主要未完成原因：`time_budget`、`exploration_exhausted_incomplete`、`persistent_stagnation`、`unrecoverable_fault`。恢复上限/超时、恢复时取消仍失败、登记回执缺失及策略错误另外保留具体故障原因：`recovery_limit`、`recovery_timeout`、`unrecoverable_cancel_failure`、`registration_ack_timeout`、`invalid_strategy_decision`、`strategy_exception`。

## 历史实现记录（当前确认策略见上方第四版）

1. “确认成功”与“登记接受”分开，新增登记回执/快照；不直接调用已有 TargetRegister。已有模块当前只收整数 ID，且 `complete` 实际为属性，本核心保持通用 ID；今后需在适配层对齐，不能悄悄强转字符串 ID。
2. 旧目标有效性没有原输入事件，因此新增 `GOAL_VALIDATED` 与 `VALIDATE_GOAL`。无回应或迟到视为不能继续旧目标，重新选点。
3. 确认失败包含显式失败、超时、确认期间失去传感器后恢复，以及登记拒绝。默认前两次失败用短冷却，第三次起每次失败用长冷却；次数不在冷却结束后重置，但所需 ID 不会在本次运行中被永久放弃（2026-11-15 修改，原实现为耗尽后不再确认）。缺少登记回执属于结果不确定，直接有限终止，避免重复提交。
4. 所有恢复都要求取消屏障与外部健康恢复。正常导航恢复还需外部验证；来源是 CONFIRM 则一次失败并 RESUME；来源是扫描则重启扫描。因取消失败进入恢复后，待确认候选被放弃，恢复后处理原目标，需新检测才重试。
5. 选点/扫描时发现候选也发送幂等取消和 STOP。STOP 包括停止扫描/确认运动；扫描被候选打断时，确认结束后（成功、失败、超时或确认期间恢复）直接在原视点重新执行一次完整扫描，不再询问目标有效性（2026-11-15 修改，原实现由外部有效性反馈决定，可能丢掉未完成的扫描）。两种策略行为相同。
6. 同时事件使用批量处理与上述压制规则；并列优先级按输入顺序。传感器失效时保留登记事实但把完成转换延后到下一输入。
7. 停滞以任务级事件衡量；恢复次数按全程累计（普通导航失败/超时自 2026-11-15 起不再进入恢复、不计入次数），无目标次数为“初次加额外复查”。这些属于本次实现选择，默认数值尚不是实验结论。
8. 本次没有 ROS 节点、真实 Proposed、地图导航验证、视觉/TF 处理或目标登记模块集成，也未修改 `frontiers`、`target_register` 和 `01_planning/work_progress.md`。
9. 扫描失败与扫描超时（2026-11-26 修改）：原实现中扫描失败没有专用事件，只能等扫描期限到期后进入 HALT_RECOVER，恢复后又在同一视点重新扫描。tf_comparison_20261126 的 tf_restamp_02 中，视点 (4.88, 1.63) 的 Spin 四次以 703（前方碰撞）被拒，三次进入恢复后以 `recovery_limit` 终止。现新增 `SWEEP_FAILED`：动作已结束，直接重新选点；扫描超时先经取消屏障再重新选点；两者都不占用 `recovery_limit`，也不在原视点重试。失败的视点已由选点器的到访记录推迟，因此不再随 `SELECT_GOAL` 附带 `failed_goal`。因传感器故障中断的扫描，恢复后仍重新扫描一次；若再次被拒，同样直接选点。连续失败仍受停滞计时与总预算约束。
10. 牌子停车不计入停滞（2026-12-03 修改）：远处确认单独计次后，一块难确认的牌子最多要停 8 次（近处 4 次、远处 4 次），每次约 10 s。12-03 重跑的 v3r_blocked_baseline_01 中，一块 ELECTRIC 连续失败 6 次，占了 120 s 无进展时间里的 69 s，任务在 283 s 以 `persistent_stagnation` 结束。现在从进入牌子停车（取消目的为 align/confirm，或处于 CONFIRM，或非墙面起始的 TURNING）到离开，这段时间不计入停滞计时；停车期间若有进展（如登记回执），从该时刻起算。累计时间记在 `sign_stop_s`。每次停车仍受确认次数上限约束，整局仍受 600 s 预算约束。
