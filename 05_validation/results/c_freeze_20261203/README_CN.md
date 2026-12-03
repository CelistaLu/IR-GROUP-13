# C 侧冻结清单（2026-12-03）

正式实验期间，C 这边冻结以下内容：代码版本、任务参数、运行选项，以及 C 在集成中固定的队友版本。评估方冻结的内容（评分器、容差、对齐文件、真值参考点）见[策略说明](../b_d_strategy_brief_20261203/README_CN.md)第 8 节。

本目录没有改动任何代码或参数，只记录当前固定版本，并提供逐局核对的工具。

## 冻结了什么

| 项目 | 冻结值 | 怎么核对 |
|---|---|---|
| C 代码 | 提交 `ab5b10d`；`03_src` 下全部 67 个 `.py` 文件的 SHA256 | 与每局 `test_context.json` 的 `mission_source_sha256` 逐个比较 |
| 任务参数文件 | `mission.yaml` 的 SHA256 | 清单字段 `mission_yaml_sha256` |
| 实际加载的任务参数 | 97 个两种策略共用的参数，加 6 个只有 Proposed 才有的 `proposed.*` 参数 | 与每局 `run_context.json` 的 `parameters` 逐项比较 |
| 每局不同的参数 | `run_id`、`scene`、`strategy`、`output_root`、`scenarios_file`（本机路径）、`slam_params_file`（必须为空） | 只检查取值是否合法 |
| 运行选项 | `--test search`、连续检测器 `18ed6ef`、`class_position`、开启墙面补看、Spin 限速 0.5 rad/s、不传 `--slam-params-file` | 读 `test_context.json` |
| 队友版本 | B `60116ee`、A 连续检测器 `18ed6ef`、A 单牌检测器 `6306b80` | `teammate_source_versions` |
| 场景清单和 SLAM 配置的内容 | `scenarios.yaml`、B 的 `slam.yaml`（S1）的 SHA256 | `run_context.json` 记录的哈希 |
| SLAM 实际生效值 | 5 个回环参数和 2 个最小移动门槛 | 读 `slam_actual_params.json`（需要 `--record-slam-inputs`） |

**清单的来源：** 冻结值来自 git 提交 `ab5b10d` 本身，以及两局固定版本运行：12-02 冒烟 `bpin60116ee_branch_proposed_01`（Proposed）和 12-02 新克隆试跑 `dryrun_branch_baseline_01`（Baseline）。这两局的 67 个源码哈希都与 `ab5b10d` 完全一致，两种策略的共用参数也逐项相同。

## 文件

- [c_freeze_manifest.json](c_freeze_manifest.json)：冻结清单。
- [check_c_freeze.py](check_c_freeze.py)：逐局核对脚本，只用 Python 标准库。
- [build_manifest.py](build_manifest.py)：生成清单的脚本，用来说明清单是怎么来的。正式实验期间不要重新生成。

## 每局怎么核对

在 C 克隆的根目录运行：

```bash
python3 05_validation/results/c_freeze_20261203/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- 最后一行为 `RESULT PASS`、退出码为 0，表示这一局用的是冻结版本。
- `FAIL` 会列出具体哪个文件、哪个参数或哪个选项不一致。这样的局不要并进正式结果，请把输出发给 C。
- `WARN` 表示这一局没有加 `--record-slam-inputs`，所以 SLAM 实际值没有核对，其余项照常检查。

## 已做的测试

| 测试 | 结果 |
|---|---|
| 12-02 冒烟（Proposed，固定版本） | PASS |
| 12-02 新克隆试跑（Baseline，固定版本） | PASS |
| 12-01 S1 回归 `slams1_blocked_proposed_01`（旧版本） | FAIL，共 8 项：3 个测试入口脚本不同、没有记录队友版本、检测器是 `ea4a210`、通过文件传入了 SLAM 参数 |
| 把冒烟那局的两个参数改掉（预算改为 900 s、保护距离改为 1 m） | FAIL，正好报出这两项 |

## 中途必须修改时

如果正式实验期间必须修改 C 的代码或参数：

1. 修改后的提交另外生成一份新的冻结清单，放在新的日期目录里。
2. 修改前后的运行分成两个批次记录，不混在一起统计。

本目录的清单保持不变。
