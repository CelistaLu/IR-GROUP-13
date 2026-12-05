# C 侧冻结清单，第四版（2026-12-03）

第四版代码提交为 `4749fd1`，取代第三版 `25c3d6f`。本版在 ROS 2 Jazzy 和 Gazebo 仿真中验证。新运行按本目录清单核对。历史运行分三批单独统计。[第一版 `ab5b10d`](../c_freeze_20261203/README_CN.md) · [第二版 `df89566`](../c_freeze_20261203_v2/README_CN.md) · [第三版 `25c3d6f`](../c_freeze_20261203_v3/README_CN.md)

## 和第三版相比改了什么

**纠错。** 第三版冻结说明和给 D 的第三版说明中，C 把位置误差的评分要求写成了尚不清楚。12-03 小组已明确，**同类别、一对一、三维位置误差 ≤10 cm 的匹配数为主，同时报告 ≤25 cm 的匹配数及运行时登记数**。两个容差分别配对。超出容差的登记计为误报（false positive），对应未匹配的真牌计为漏检（false negative）。[评分规则 §8.1](../b_d_strategy_brief_20261203/README_CN.md#81-主结果怎么报)

C 本地与 D 使用 `ab5b10d` 的运行合计有 188 条登记。按确认开始时机器人基座到牌子的水平距离分组，≤2.5 m 组有 93% 达到 10 cm 要求（误差中位数 0.03 m），2.5–3.5 m、3.5–4.5 m 和 >4.5 m 三组分别只有 39%、30%、22%。远处各组的误差中位数为 0.14–0.17 m，在 25 cm 容差下仍有 78%–100% 达标。D 的六局 blocked 中，`loop_sign_electric_04` 约四局只能在远处看到。

1. **远处成功后暂存（provisional）。** 在 >2.5 m 处开始的确认成功后，保存这块牌的位置、图像证据和确认时刻，再次从远处看到它时跳过。远处只有失败才消耗预算，近处机会保留。
2. **主动重访（revisit），近处登记优先。** 暂存牌子进入重访队列。优先选牌子正前方的可达视点，所有为暂存牌子选择的目标点都距牌子 ≤2.25 m，给导航（Nav2）预留 0.25 m 到达容差。若后续从 ≤2.5 m 处成功确认，按近处结果登记，被接受后丢弃暂存。角度门限继续为 60°。
3. **结束时备用登记（fallback）。** 只要仍有暂存，运行期间就不能以“全部登记”提前完成。前沿、重访及其他候选用尽后，沿用探索耗尽及复查规则。预算到点、探索耗尽、停滞或其他结束原因均先保留原判定，再处理尚未近处登记的暂存结果，最后写结果文件。代价是部分运行会花更久去寻找近处视角。
4. **两处行为调整（无新参数）。** 停稳后按当时位姿重新判断距离：近处触发的牌子停稳时已超过 2.5 m，且远处次数已用完或已有暂存时，放弃这次确认、不消耗次数（转换原因 `confirmation_range_unavailable`），第三版算作一次近处尝试。到达重访点时也检查 60° 入射角（`revisit_arrival`，原因 `sign_too_oblique`），第三版到达重访点时不检查角度。

| 项目 | 第三版 | 第四版 |
|---|---|---|
| C 代码 | `25c3d6f` | `4749fd1`，`03_src` 下 68 个 Python 文件纳入哈希核对 |
| 远处/近处预算 | 各 4 次，远处成功即登记 | 各 4 次，远处首次成功暂存，近处登记优先，必要时结束前备用 |
| 正面重访与停滞计时 | 先正面重访，牌子停车从 120 s 停滞计时扣除 | 沿用两项规则，暂存牌子的重访只选近点 |
| 清单的参数参考运行 | `v3f_branch_baseline_01`、`v3f_branch_proposed_01` | `v4_branch_baseline_01`、`v4_branch_proposed_01` |

**第四版沿用第三版的参数值。** 暂存、近处优先和结束备用是固定行为，无新增参数。[策略简报 §5.4、§7](../b_d_strategy_brief_20261203/README_CN.md) · [分支 README §4.1–4.2](../../../README.md)

## 冻结了什么

| 项目 | 冻结值 | 怎么核对 |
|---|---|---|
| C 代码 | `4749fd1` 中 `03_src` 下全部 Python 源码与测试 | 逐个比较清单与 `test_context.json` 的 `mission_source_sha256` |
| 任务参数文件 | `mission.yaml` 的 SHA256 | 清单的 `mission_yaml_sha256` |
| 实际任务参数 | 固定共用 100 项，Proposed 另有 6 项 | 逐项核对 `run_context.json` 的 `parameters` |
| 逐局变化的参数 | `run_id`、`scene`、`strategy`、`output_root`、`scenarios_file`、`slam_params_file`（须为空） | 按清单核对 |
| 启动选项 | `--test search`、连续检测器（continuous detector）、`class_position`、墙面补看开启、Spin 限速 0.5 rad/s、不传 `--slam-params-file` | 核对 `test_context.json` |
| 队友版本 | B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80` | 核对 `teammate_source_versions` |
| 场景清单与同步定位建图（SLAM） | `scenarios.yaml`、B 的 S1 `slam.yaml` 的 SHA256，5 个回环参数和 2 个最小移动门槛 | 核对 `run_context.json` 和 `slam_actual_params.json`；录制时使用 `--record-slam-inputs` |

清单使用代码提交 `4749fd1` 和第四版两局 branch 的实测参数生成。Baseline 每局记录 106 个任务参数，Proposed 记录 112 个。

## 文件

- [冻结清单（manifest）](c_freeze_manifest.json)
- [逐局核对脚本](check_c_freeze.py)，逐字节复制第三版，默认读同目录清单。
- [清单生成脚本](build_manifest.py)，记录提交、参考运行和数据来源。
- [参考运行与反例的核对输出](reference_run_checks.txt)

## 每局怎么核对

在 C 的克隆中更新至 `4749fd1` 并重新编译 `g13_mission`。每局跑完后，在克隆根目录运行以下命令：

```bash
python3 05_validation/results/c_freeze_20261203_v4/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

`RESULT PASS` 和退出码 0 表示该局通过冻结配置核对。`FAIL` 会列出差异，可据此核查本局所属批次。未录制 SLAM 输入会出现 `WARN`，此时 SLAM 实际参数缺少核对依据。冻结核对与目标精度评分是两个独立步骤。

## 已做的测试

| 核对项目 | 实际结果 |
|---|---|
| 第四版六局参考运行，branch / loop / blocked 各 Baseline 和 Proposed | 6 局全部 `RESULT PASS`，退出码 0 |
| 第三版参考运行作为反例 | `v3f_branch_baseline_01`：`RESULT FAIL (13)`，退出码 1（12 个源码文件不同，缺 1 个新增测试文件） |
| 状态机、前沿、目标登记器与节点测试（WSL） | mission_control 138/138、frontiers 65/68（3 个是原有的 `test_layout_evaluation` 错误，与本次改动无关）、target_register 17/17、ros/g13_mission/tests 111/111 |

## 六局参考运行的结果

每个场景与策略组合各跑一局，以下为 C 的仿真粗算。对每个容差分别按同类别、一对一的三维距离配对。先取最多匹配，再取总距离最小的配对。真值取牌面中心（模型原点沿 yaw 前移 1 cm），世界坐标减去出生位姿，z 减 0.01 m。blocked 使用 loop 的真值。

| 运行 | 结束原因 | 仿真用时（s） | 登记数 | ≤10 cm 匹配数 | ≤25 cm 匹配数 | 备用登记数 | 牌子停车（s） | 最长无进展，含停车（s） | 最长无进展，扣除停车（s） |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `v4_branch_baseline_01` | 全部登记 | 152.2 | 3 | 3 | 3 | 0 | 35.0 | 35.6 | 30.2 |
| `v4_branch_proposed_01` | 全部登记 | 135.6 | 3 | 3 | 3 | 0 | 55.8 | 43.4 | 19.4 |
| `v4_loop_baseline_01` | 全部登记 | 440.4 | 6 | 6 | 6 | 0 | 115.0 | 69.2 | 36.2 |
| `v4_loop_proposed_01` | 全部登记 | 370.4 | 6 | 4 | 6 | 0 | 33.8 | 34.6 | 30.0 |
| `v4_blocked_baseline_01` | 预算到点 | 601.4 | 4 | 3 | 4 | 0 | 28.2 | 70.6 | 70.6 |
| `v4_blocked_proposed_01` | 预算到点 | 601.6 | 5 | 3 | 4 | 0 | 96.0 | 78.4 | 56.2 |
| **合计** | | | **27** | **22** | **26** | **0** | | | |

| 批次（每个条件 1 局） | branch + loop（4 局）：登记 / ≤10 cm / ≤25 cm | branch + loop 用时（s） | blocked（2 局）：登记 / ≤10 cm / ≤25 cm | 合计：登记 / ≤10 cm / ≤25 cm |
|---|---|---|---|---|
| 第二版 `final_*`（`df89566`，远处一律不确认） | 17 / 16 / 17 | 267、175、601（预算到点）、547 | C 未跑 | 17 / 16 / 17 |
| 第三版 `v3f_*`（`25c3d6f`，远处成功即登记） | 18 / 12 / 16 | 95、145、446、322 | 10 / 5 / 10 | 28 / 17 / 26 |
| 第四版 `v4_*`（`4749fd1`，远处只作备用） | 18 / 16 / 18 | 152、136、440、370 | 9 / 6 / 8 | 27 / 22 / 26 |

用时依次为 branch Baseline、branch Proposed、loop Baseline、loop Proposed。三个版本的场景组成和局数不同，每个条件只有 1 局，路线差异很大，这张表只说明趋势，不能当作策略或版本优劣的统计结论。

第三版六局 `v3f_*` 共 28 条登记，≤10 cm 为 17/28，≤25 cm 为 26/28。11 条超出 10 cm 的登记中，10 条来自远处。第二版四局 `final_*` 中，≤10 cm 为 16/17。分母为对应批次的登记数。每种条件仅一局，样本量及场景组成也不同，策略优劣需由正式批量实验评估。

**C 对六局的观察（仿真，C 的粗算）：**

- **暂存的牌全部在近处重新确认。** 六局共有 10 次暂存（确认距离 2.51–7.00 m），10 次都在之后被近处登记替换，`far_fallback_count` 六局都是 0。备用登记这条路径在仿真里还没用上，目前只由单元测试和节点测试覆盖（写入 `targets.json`、`summary.json`，以及定位跳变时的坐标修正）。
- **替换有效。** 这 10 次暂存的位置只有 2 次在 10 cm 内（0.05 m 和 0.10 m），其余为 0.15–0.30 m；被近处结果替换后有 7 次在 10 cm 内。例如 blocked 的 `electric_04` 在 7.0 m 外暂存时误差 0.30 m，近处登记后为 0.06 m。
- **近处也不保证 10 cm。** 27 次登记全部来自近处确认（确认距离 1.18–2.48 m），其中 5 次超出 10 cm（0.107–0.254 m）。超出 25 cm 的只有 `v4_blocked_proposed_01` 的 `electric_04`：近处 2.12 m 登记误差 0.254 m，同一块牌在 2.60 m 外暂存时也是 0.264 m。C 推测这更像这一局地图在那一带的偏差，而不是确认距离造成的，但没有进一步核实。
- **代价是部分局用时变长。** 只有暂存、没有近处登记时，任务不会以“全部登记”提前结束。`v4_branch_baseline_01` 的 ELECTRIC 在 63 s 从 4.8 m 外暂存，到 153 s 才在近处登记，比第三版同条件多用约 58 s；loop Proposed 多用约 49 s。
- **blocked Baseline 只登记了 4/6，比第三版少了 `valve_03`。** 机器人到 594 s 才第一次看到这块牌，598 s 开始确认时预算到点。两局路线从最初两个前沿点起就不同，前沿选择不读取登记或暂存状态，主要是仿真随机性：D 的六局 blocked 里这块牌的登记时刻为 107–601 s，第三版 `v3_blocked_proposed_01` 也漏过它。但这一局为一块暂存牌重访，在 340–390 s 用了约 50 s，也可能有影响。每个条件 1 局，无法区分。
- **没有停滞、故障恢复或定位跳变。** 最长无进展含停车为 78.4 s，扣除停车后不超过 70.6 s，都在 120 s 以内。三次重访到达时，牌子都已在途中被近处登记。两处行为调整（停稳后距离超限放弃、重访到达检查入射角）在六局中都没有触发。

**blocked 的可观测上限为 5/6，每局都会跑满 600 s 仿真预算。** (0, 4.05) m 处的挡板 `blocked_north_branch` 宽 2.56 m、高 0.9 m，遮住北支路的 `loop_sign_valve_02`。C 和 D 现有的 16 局 blocked（含第四版两局）都没有检测到它。比较 blocked 的登记数和 `targets.json` 中逐牌的 `first_confirmed_at`，跨局比较经过时间可减去 `summary.json.start_sim_time`。总用时反映 600 s 预算。

## 日志字段

- `targets.json` 每条登记的 `confirm_source` 为 `near` 或 `far_fallback`。`confirm_distance_m` 是开始该次确认时机器人基座到牌子估计位置的水平距离。备用登记保留原确认时刻 `first_confirmed_at`、图像引用和有效帧数。发生定位跳变时，坐标按定位保护规则换入登记时的地图坐标系。
- `summary.json` 的 `provisional_count`、`provisional_ids` 是曾暂存的数量与 ID，`far_fallback_count`、`far_fallback_ids` 是实际备用登记的数量与 ID。`core_completed` 与 `core_termination_reason` 仍反映运行期间的结束判定，最终登记总数可以因备用登记增加。`sign_stop_s` 记录扣除的牌子停车仿真秒数。
- `nav_goals.jsonl` 用 `provisional_stored`、`provisional_discarded`、`far_fallback_registered` 记录三类事件。`transitions.jsonl` 的动作列表（`actions`）分别包含 `STORE_PROVISIONAL`、`DISCARD_PROVISIONAL` 和带 `confirm_source=far_fallback` 的 `SUBMIT_REGISTRATION`。
- **已知日志细节。** `START_CONFIRM` 中原有的 `attempt` 表示近处已用次数，因此尚未做过近处确认时，远处窗口的 `attempt` 显示 0。远处确认看 `far` 和 `far_attempts`。

## 中途必须修改时

改动后的代码使用新的提交和新的冻结目录。正式运行按各自冻结版本分批统计。
