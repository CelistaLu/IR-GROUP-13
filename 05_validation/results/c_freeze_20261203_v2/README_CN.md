# C 侧冻结清单，第二版（2026-12-03）

12-03 晚 C 改了牌子确认规则，所以按上一版清单的约定重新冻结：新提交另外生成一份清单，放在新目录里。上一版 [c_freeze_20261203](../c_freeze_20261203/README_CN.md)（`ab5b10d`）保持不变。

**从现在起的正式运行，都用本目录的清单核对。** 用 `ab5b10d` 跑的局单独作为一个批次，不和新版本的局混在一起统计。

所有结果都来自 Gazebo 仿真，不是实体机器人。

## 和上一版相比改了什么

代码提交 `df89566`，改动只在 C 的确认环节，探索策略和其余参数不变：

1. **确认距离门限**（新参数 `sign.max_confirm_range_m` = 2.5 m）。离机器人超过 2.5 m 的候选不停车、不占确认次数，走近后再触发。原因：D 在 12-03 跑的两局 branch，ELECTRIC 都在 4.1–5.4 m 外被看到，4 次确认机会在前 131 s 全部用完，之后走近了也不能再确认。
2. **确认角度门限**（新参数 `sign.max_confirm_incidence_deg` = 60°）。牌面朝向由牌子后面已建图的墙面拟合得到。相机偏离牌面法线超过 60° 的候选不停车、不占确认次数，记为待重访。原因：相机在 2.5 m 以内时，超过 60° 开始的确认 30 次只成功 4 次；60° 以内是 185 次成功 137 次。
3. **重访先去牌子正前方**（偏离牌面法线 0°、±20°、±40°，离牌子约 1.3 m 或 1.6 m）。找不到单一墙面时，仍按原来的方式沿视线挪动。原因：loop 里有一块 ELECTRIC 一直在 73–76° 的斜角确认失败，原来的重访沿同一条视线挪，角度不变。

详细说明见分支 README §4.1、§4.2，以及[策略说明](../b_d_strategy_brief_20261203/README_CN.md) §5.4。

和上一版清单逐项比较，只有这些不同：

| 项目 | 上一版 | 本版 |
|---|---|---|
| C 代码 | `ab5b10d` | `df89566`：`03_src` 里 67 个 `.py` 中有 9 个不同（3 个功能文件、1 个状态机调用、5 个测试文件） |
| 两种策略共用的参数 | 97 个 | 99 个，多了上面 2 个门限参数，其余取值不变 |
| 参考运行 | `bpin60116ee_branch_proposed_01`、`dryrun_branch_baseline_01` | `final_branch_proposed_01`、`final_branch_baseline_01` |

队友版本（B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80`）、运行选项、`mission.yaml`、场景清单和 SLAM 配置的哈希、SLAM 实际生效值、6 个 Proposed 专用参数，都和上一版相同。

## 冻结了什么

| 项目 | 冻结值 | 怎么核对 |
|---|---|---|
| C 代码 | 提交 `df89566`；`03_src` 下全部 67 个 `.py` 文件的 SHA256 | 与每局 `test_context.json` 的 `mission_source_sha256` 逐个比较 |
| 任务参数文件 | `mission.yaml` 的 SHA256 | 清单字段 `mission_yaml_sha256` |
| 实际加载的任务参数 | 99 个两种策略共用的参数，加 6 个只有 Proposed 才有的 `proposed.*` 参数 | 与每局 `run_context.json` 的 `parameters` 逐项比较 |
| 每局不同的参数 | `run_id`、`scene`、`strategy`、`output_root`、`scenarios_file`（本机路径）、`slam_params_file`（必须为空） | 只检查取值是否合法 |
| 运行选项 | `--test search`、连续检测器 `18ed6ef`、`class_position`、开启墙面补看、Spin 限速 0.5 rad/s、不传 `--slam-params-file` | 读 `test_context.json` |
| 队友版本 | B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80` | `teammate_source_versions` |
| 场景清单和 SLAM 配置的内容 | `scenarios.yaml`、B 的 `slam.yaml`（S1）的 SHA256 | `run_context.json` 记录的哈希 |
| SLAM 实际生效值 | 5 个回环参数和 2 个最小移动门槛 | 读 `slam_actual_params.json`（需要 `--record-slam-inputs`） |

**清单的来源：** git 提交 `df89566` 本身，以及 12-03 用这个提交跑的两局 branch：`final_branch_baseline_01` 和 `final_branch_proposed_01`。这两局的 67 个源码哈希都与 `df89566` 完全一致，两种策略的共用参数也逐项相同。

## 文件

- [c_freeze_manifest.json](c_freeze_manifest.json)：冻结清单。
- [check_c_freeze.py](check_c_freeze.py)：逐局核对脚本，与上一版完全相同，只用 Python 标准库。默认读取同目录下的清单。
- [build_manifest.py](build_manifest.py)：生成清单的脚本，用来说明清单是怎么来的。正式实验期间不要重新生成。
- [reference_run_checks.txt](reference_run_checks.txt)：4 局参考运行的核对输出。

## 每局怎么核对

先把 C 的代码更新到 `df89566`，并重新编译 `g13_mission`。然后在 C 克隆的根目录运行：

```bash
python3 05_validation/results/c_freeze_20261203_v2/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- 最后一行为 `RESULT PASS`、退出码为 0，表示这一局用的是本版冻结的代码、参数和运行选项。
- `FAIL` 会列出具体哪个文件、哪个参数或哪个选项不一致。这样的局不要并进正式结果，请把输出发给 C。
- `WARN` 表示这一局没有加 `--record-slam-inputs`，所以 SLAM 实际值没有核对，其余项照常检查。
- 如果代码没有更新或没有重新编译，会报 9 个源码哈希不同，以及缺少 2 个门限参数。

## 已做的测试

| 测试 | 结果 |
|---|---|
| 4 局参考运行（branch、loop，各 Baseline、Proposed） | 全部 PASS |
| 上一版的参考运行 `dryrun_branch_baseline_01`（`ab5b10d`） | FAIL，共 11 项：9 个源码文件不同，缺少 2 个门限参数 |
| 12-03 只加了距离门限的中间版本 `gate_branch_proposed_01` | FAIL，共 8 项：7 个源码文件不同，缺少角度门限参数 |
| 单元测试与节点测试 | mission_control 128、target_register 17、节点 107 全部通过；frontiers 65 个里有 3 个是原有错误（`test_layout_evaluation` 找不到 A 旧路径下的 xacro），与本次改动无关 |

## 4 局参考运行的结果

每种条件只跑了 1 局，只能说明新版本能正常跑完，不能当作统计结论。

| 运行 | 场景 / 策略 | 结束原因 | 用时（仿真） | 登记 | 确认次数 |
|---|---|---|---|---|---|
| `final_branch_baseline_01` | branch / Baseline | 全部登记 | 267 s | 3/3 | 3，无失败 |
| `final_branch_proposed_01` | branch / Proposed | 全部登记 | 175 s | 3/3 | 3，无失败 |
| `final_loop_baseline_01` | loop / Baseline | 600 s 预算到点 | 601 s | 5/6，缺 `C_ELECTRIC_2` | 6，失败 1 次（VALVE，重访后登记） |
| `final_loop_proposed_01` | loop / Proposed | 全部登记 | 547 s | 6/6 | 6，无失败 |

- 已登记牌子与真值（牌面中心，按出生位姿换到地图坐标）的距离最大约 0.10 m（loop Proposed 的一块 ELECTRIC），branch 两局都不超过 0.03 m。这只是 C 的粗算，正式评分以评估方为准。
- 距离门限每局拦下 68–109 次过远的候选，都没有停车，也没有占用确认次数。角度门限只在 loop Proposed 里触发 1 次（EXIT，61°）。
- **loop Baseline 漏掉的是 `loop_sign_electric_05`。** 这一局只在 4.2 m 和 7.5 m 处各看到它一次，被距离门限挡下；离它最近时（0.9 m）角度是 73°，A 没有发布检测。所以这块牌子既没有确认失败，也没有记为待重访；而且到 600 s 预算结束时前沿还没探索完，本来也轮不到重访。改动前（`ab5b10d` 加正面重访的中间版本）同一条件的一局，两块 ELECTRIC 都没有登记。
- 已知局限：一块牌子如果整局只在 2.5 m 以外被看到，只能靠墙面补看或后续路线靠近；距离门限本身不会安排重访。

## 中途必须修改时

1. 修改后的提交另外生成一份新的冻结清单，放在新的目录里。
2. 修改前后的运行分成不同批次记录，不混在一起统计。

本目录的清单保持不变。
