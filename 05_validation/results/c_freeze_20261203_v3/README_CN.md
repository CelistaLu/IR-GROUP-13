# C 侧冻结清单，第三版（2026-12-03）

12-03 晚 C 又改了一次牌子确认规则，所以按约定再次冻结：新提交另外生成一份清单，放在新目录里。前两版 [c_freeze_20261203](../c_freeze_20261203/README_CN.md)（`ab5b10d`）和 [c_freeze_20261203_v2](../c_freeze_20261203_v2/README_CN.md)（`df89566`）保持不变。

**从现在起的正式运行，都用本目录的清单核对。** 用 `ab5b10d` 跑的局和用 `df89566` 跑的局，各自单独作为一个批次，不和本版的局混在一起统计。

所有结果都来自 Gazebo 仿真，不是实体机器人。

## 和第二版相比改了什么

代码提交 `25c3d6f`。改动只在 C 的确认环节和停滞计时，探索策略和其余参数不变：

1. **远处确认单独计次**（新参数 `sign.max_far_attempts` = 4）。机器人离牌子超过 2.5 m 时开始的确认算远处确认。每块牌子的远处确认单独有 4 次，不占近处的 4 次。远处次数用完后，远处候选不停车，走近后再触发；近处 4 次用完，这块牌子本局放弃。
   - 第二版是超过 2.5 m 一律不确认。D 在 12-03 用 `ab5b10d` 跑的 6 局 blocked 里，一块 ELECTRIC 有 4 局只能在 3.9–4.8 m 外看到；超过 2.5 m 开始的确认 23 次成功 10 次。
   - 按 D 那 8 局（6 局 blocked、2 局 branch）的确认记录回放：第二版的规则会丢掉 32 次登记中的 10 次，第三版 32 次都保留。回放假设路线不变，只是估计。
2. **重访时沿视线的位置先放在 2.5 m 以内**（离牌子最多 2.25 m，留出 Nav2 的到达误差），都到不了才用更远的点。
   - 原因：第三版第一轮试跑的 loop Proposed 里，一块 ELECTRIC 的重访点在 2.5 m 以外，到了重访点也只能做远处确认。
3. **为牌子停车的时间不计入 120 s 停滞计时**。没有新参数；`summary.json` 新增 `sign_stop_s`，记录这段时间。停车指等待停稳、转向牌子、确认，不包括墙面补看的起始转向。
   - 原因：远处单独计次后，一块难确认的牌子最多要停 8 次，每次约 10 s。第二轮试跑的 `v3r_blocked_baseline_01` 里，一块 ELECTRIC 连续确认失败 6 次（远处 4 次、近处 2 次），占了 120 s 无进展时间里的 69 s，任务在 283 s 以 `persistent_stagnation` 结束。

距离阈值 2.5 m、角度门限 60°、正面重访都和第二版相同。详细说明见分支 README §4.1、§4.2，以及[策略说明](../b_d_strategy_brief_20261203/README_CN.md) §4.1、§5.4。

和第二版清单逐项比较，只有这些不同：

| 项目 | 第二版 | 本版 |
|---|---|---|
| C 代码 | `df89566` | `25c3d6f`：`03_src` 里 67 个 `.py` 中有 7 个不同（3 个功能文件、节点、3 个测试文件） |
| 两种策略共用的参数 | 99 个 | 100 个，多了 `sign.max_far_attempts`，其余取值不变 |
| 参考运行 | `final_branch_proposed_01`、`final_branch_baseline_01` | `v3f_branch_proposed_01`、`v3f_branch_baseline_01` |

队友版本（B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80`）、运行选项、`mission.yaml`、场景清单和 SLAM 配置的哈希、SLAM 实际生效值、6 个 Proposed 专用参数，都和第二版相同。

## 冻结了什么

| 项目 | 冻结值 | 怎么核对 |
|---|---|---|
| C 代码 | 提交 `25c3d6f`；`03_src` 下全部 67 个 `.py` 文件的 SHA256 | 与每局 `test_context.json` 的 `mission_source_sha256` 逐个比较 |
| 任务参数文件 | `mission.yaml` 的 SHA256 | 清单字段 `mission_yaml_sha256` |
| 实际加载的任务参数 | 100 个两种策略共用的参数，加 6 个只有 Proposed 才有的 `proposed.*` 参数 | 与每局 `run_context.json` 的 `parameters` 逐项比较 |
| 每局不同的参数 | `run_id`、`scene`、`strategy`、`output_root`、`scenarios_file`（本机路径）、`slam_params_file`（必须为空） | 只检查取值是否合法 |
| 运行选项 | `--test search`、连续检测器 `18ed6ef`、`class_position`、开启墙面补看、Spin 限速 0.5 rad/s、不传 `--slam-params-file` | 读 `test_context.json` |
| 队友版本 | B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80` | `teammate_source_versions` |
| 场景清单和 SLAM 配置的内容 | `scenarios.yaml`、B 的 `slam.yaml`（S1）的 SHA256 | `run_context.json` 记录的哈希 |
| SLAM 实际生效值 | 5 个回环参数和 2 个最小移动门槛 | 读 `slam_actual_params.json`（需要 `--record-slam-inputs`） |

**清单的来源：** git 提交 `25c3d6f` 本身，以及 12-03 用这个提交跑的两局 branch：`v3f_branch_baseline_01` 和 `v3f_branch_proposed_01`。这两局的 67 个源码哈希都与 `25c3d6f` 完全一致，两种策略的共用参数也逐项相同。

## 文件

- [c_freeze_manifest.json](c_freeze_manifest.json)：冻结清单。
- [check_c_freeze.py](check_c_freeze.py)：逐局核对脚本，与前两版完全相同，只用 Python 标准库。默认读取同目录下的清单。
- [build_manifest.py](build_manifest.py)：生成清单的脚本，用来说明清单是怎么来的。正式实验期间不要重新生成。
- [reference_run_checks.txt](reference_run_checks.txt)：6 局参考运行和 2 个反例的核对输出。

## 每局怎么核对

先把 C 的代码更新到 `25c3d6f`，并重新编译 `g13_mission`。然后在 C 克隆的根目录运行：

```bash
python3 05_validation/results/c_freeze_20261203_v3/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- 最后一行为 `RESULT PASS`、退出码为 0，表示这一局用的是本版冻结的代码、参数和运行选项。
- `FAIL` 会列出具体哪个文件、哪个参数或哪个选项不一致。这样的局不要并进正式结果，请把输出发给 C。
- `WARN` 表示这一局没有加 `--record-slam-inputs`，所以 SLAM 实际值没有核对，其余项照常检查。
- 从第二版更新时，如果代码没有更新或没有重新编译，会报 7 个源码哈希不同，以及缺少参数 `sign.max_far_attempts`。

## 已做的测试

| 测试 | 结果 |
|---|---|
| 6 局参考运行（branch、loop、blocked，各 Baseline、Proposed） | 全部 PASS |
| 第二版的参考运行 `final_branch_baseline_01`（`df89566`） | FAIL，共 8 项：7 个源码文件不同，缺少 `sign.max_far_attempts` |
| 改停滞计时之前的试跑 `v3r_blocked_baseline_01` | FAIL，共 3 项：3 个源码文件不同 |
| 单元测试与节点测试 | mission_control 133、target_register 17、节点 107 全部通过；frontiers 67 个里有 3 个是原有错误（`test_layout_evaluation` 找不到 A 旧路径下的 xacro），与本次改动无关 |

## 6 局参考运行的结果

每种条件只跑了 1 局，只能说明新版本能正常跑完，不能当作统计结论。

| 运行 | 场景 / 策略 | 结束原因 | 用时（仿真） | 登记 | 确认次数 | 为牌子停车 |
|---|---|---|---|---|---|---|
| `v3f_branch_baseline_01` | branch / Baseline | 全部登记 | 95 s | 3/3 | 6，失败 3 | 45 s |
| `v3f_branch_proposed_01` | branch / Proposed | 全部登记 | 145 s | 3/3 | 7，失败 4 | 55 s |
| `v3f_loop_baseline_01` | loop / Baseline | 全部登记 | 446 s | 6/6 | 10，失败 4 | 68 s |
| `v3f_loop_proposed_01` | loop / Proposed | 全部登记 | 322 s | 6/6 | 7，失败 1 | 33 s |
| `v3f_blocked_baseline_01` | blocked / Baseline | 600 s 预算到点 | 602 s | 5/6，缺 `C_VALVE_2` | 10，失败 5 | 78 s |
| `v3f_blocked_proposed_01` | blocked / Proposed | 600 s 预算到点 | 602 s | 5/6，缺 `C_VALVE_2` | 5，无失败 | 17 s |

- **blocked 两局缺的都是 `loop_sign_valve_02`。** C 之前核对过，这块牌子在 blocked 场景里从能到达的位置看不到。两局登记的都是另一块 VALVE（`valve_03`）。
- **远处确认的代价是位置误差更大。** 6 局共开始远处确认 29 次，成功 12 次；28 块登记里有 12 块来自远处确认。
  - 远处确认登记的牌子，与真值（牌面中心，按出生位姿换到地图坐标）的距离平均 0.17 m，最大 0.36 m（loop Baseline 的 `electric_04`，在 5.8 m 处确认）。
  - 近处确认登记的 16 块平均 0.03 m，最大 0.12 m。第二版 4 局参考运行全部是近处确认，最大约 0.10 m。
  - 这只是 C 的粗算，正式评分以评估方为准。评分对位置误差的要求，C 目前不清楚。
- **停滞：** 6 局里最长一段没有进展的时间是 79 s（blocked Baseline 的最后 79 s，期间没有确认）。即使按改之前的算法（确认时间也算），也都在 120 s 以内。
- **远处次数用完后被挡下的候选：** branch Baseline 1 次，branch Proposed 25 次，loop Baseline 2 次，blocked Baseline 8 次，都没有停车。角度门限只在 loop Baseline 触发 2 次（ELECTRIC，68–73°）。
- **重访：** loop Baseline 和 blocked Baseline 各安排了 1 次重访，都是 `electric_05`。两次都是在去重访点的路上，走到离牌子 2.3 m 时确认成功。
- 第二版 loop Baseline 那一局到 600 s 仍缺 `electric_05`，本版同条件 446 s 全部登记。每种条件只有 1 局，不能据此下结论。

## 中途必须修改时

1. 修改后的提交另外生成一份新的冻结清单，放在新的目录里。
2. 修改前后的运行分成不同批次记录，不混在一起统计。

本目录的清单保持不变。
