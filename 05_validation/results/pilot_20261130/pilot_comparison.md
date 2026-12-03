# 连续检测 pilot 逐次结果

同场景依次排列 Baseline 第一次、Proposed 第一次、Baseline 第二次、Proposed 第二次。各策略每场景计划两次，种子不受控。此前的运行使用旧检测器，数据口径不同。

表中“—”表示缺少记录或该项不适用。距离与耗时分布按样本数、最小值、Q1、中位数、Q3、最大值列出。V 的门槛为 0.25 m²。尝试条目按类别与位置重建；每次尝试的时间和位置可在逐次指标中查看。离线位置误差取最近同类真值牌的水平距离；各登记点的匹配对象和误差、各真值牌最早达到合格视角的时间见离线真值文件。

## 实验条件与复核

W 使用 C 分支 `features/C_mission_planning` 的工作树（HEAD `b66dd8a`），保留已有 Proposed 和距离保护改动。本轮仅修改启动器，新增启动参数与空 ID 链路测试。A 的 `ea4a210` 由本机 git archive 导出。B 使用基于 `f688e69` 的既有本地开关。每次只启动一个连续检测器，C 用 class_position 关联。旧版 legacy 分支保留原来的三个按类检测器。真值评估在每次运行结束后读取其世界文件和记录。 [本轮源码差异](pilot_source.diff) · [备份](before/) · [本地排除规则差异](local_exclude.diff) · [A 文件哈希](a_live_continuous_sha256.json) · [B 及来源记录核对](source_preflight.json)

四组单元测试从 267/270 变为 271/274。两次均只有原有 3 项布局测试缺少 W 外的模拟地图；新增 4 项全部通过。重建 g13_mission 前后安装审计均为 43/43 文件相符。 [改前测试](units_before.log) · [改后测试](units_after.log) · [重建](rebuild.log) · [安装改前](install_before.json) · [安装改后](install_after.json)

各次独占 ROS 域并在运行前检查进程、对时服务与磁盘。step_watch 每约 20 ms 在 WSL 采样，将系统时钟相对单调时钟的负向跳变超过 50 ms 记为回跳。各次记录均包含关闭阶段。任务预算 600 仿真秒，汇总用时包含最终停稳，因此可能略超 600。共同测试夹具沿用原启动器的 Spin 上限。 [历史域核对](domain_history.json) · [冒烟门槛](smoke_gate.json) · [按次配置及关闭诊断](batch_audit.json)

## 预备冒烟

| 指标 | branch · Baseline |
| --- | --- |
| 运行状态 | 脚本通过 |
| 结束原因 | all_required_ids_registered |
| 完成 / 已验证停稳 | 是 / 是 |
| 仿真秒 / 路程 m | 121.2 / 9.074 |
| 登记数 / 各类登记数与要求数 | 3 / ELECTRIC 1/1，EXIT 1/1，VALVE 1/1 |
| 恢复 / 扫描失败 / 导航 102 | 0 / 0 / 0 |
| TF 外推日志行 / 时钟回跳次数 | 0 / 0 |
| 检测发布总条数 / 分类 | 84 / ELECTRIC 24，EXIT 25，VALVE 35 |
| 有发布的图像帧 / 同帧多块次数 | 84 / 0 |
| B 开关启动日志 / 运行上下文 | 是 / 是 |
| 映射有效 / 无效 / 空 ID | 84 / 0 / 84 |
| 映射无效原因 | 0 |
| C 触发 / 开始确认 / 确认成功 | 3 / 4 / 3 |
| 空间匹配尝试条目及次数 | ELECTRIC#3 1，EXIT#1 2，VALVE#2 1 |
| 达到 4 次上限的条目数 | 0 |
| images 文件数 / MiB | 84 / 0.241 |
| 普通前沿导航段数 | 3 |
| 低 V 时距目标 m，全部 TICK | n=59 · 0.003 / 0.45 / 0.834 / 0.982 / 1.128 |
| 低 V 时距目标 m，满 5 s 后 | n=42 · 0.003 / 0.339 / 0.624 / 0.864 / 0.965 |
| 满 5 s 的低 V TICK，距目标 <2 m / ≥2 m | 42 / 0 |
| 每段满 5 s 后首次低 V，距目标 m | n=3 · 0.009 / 0.478 / 0.948 / 0.956 / 0.965 |
| 墙面目标发出 / 到达 / 拒绝 | 0 / 0 / 0 |
| 墙面目标拒绝原因 | 0 |
| 墙面总长 / 已看 / 放弃 / 剩余 m | 26.753 / 3.45 / 0 / 23.303 |
| 墙面选点计算耗时，墙钟 s | 无样本 |
| 墙面选点提交至返回，墙钟 s | 无样本 |
| 登记水平误差中位 / 最大 m | 0.02 / 0.047 |
| 多个登记最近邻指向同一真值牌 | 无 |
| 获得合格视角的牌数 / 场景牌数 | 2 / 3 |
| 证据 | [逐次指标](metrics/pilot_smoke_branch_baseline_01.json) · [离线真值](truth/pilot_smoke_branch_baseline_01.json) · [时钟与磁盘](runs/pilot_smoke_branch_baseline_01_monitor.json) · [运行结果](runs/pilot_smoke_branch_baseline_01/test_result.json) |

## branch

| 批次 | 运行 ID | 运行状态 |
| --- | --- | --- |
| Baseline 1 | pilot_branch_baseline_01 | 脚本通过 |
| Proposed 1 | pilot_branch_proposed_01 | 脚本通过 |
| Baseline 2 | pilot_branch_baseline_02 | 脚本通过 |
| Proposed 2 | pilot_branch_proposed_02 | 脚本通过 |

| 指标 | Baseline 1 | Proposed 1 | Baseline 2 | Proposed 2 |
| --- | --- | --- | --- | --- |
| 运行状态 | 脚本通过 | 脚本通过 | 脚本通过 | 脚本通过 |
| 结束原因 | time_budget | all_required_ids_registered | time_budget | all_required_ids_registered |
| 完成 / 已验证停稳 | 否 / 是 | 是 / 是 | 否 / 是 | 是 / 是 |
| 仿真秒 / 路程 m | 601.8 / 59.282 | 197.799 / 17.722 | 601.8 / 52.239 | 108.798 / 9.732 |
| 登记数 / 各类登记数与要求数 | 2 / ELECTRIC 1/1，EXIT 0/1，VALVE 1/1 | 3 / ELECTRIC 1/1，EXIT 1/1，VALVE 1/1 | 2 / ELECTRIC 1/1，EXIT 0/1，VALVE 1/1 | 3 / ELECTRIC 1/1，EXIT 1/1，VALVE 1/1 |
| 恢复 / 扫描失败 / 导航 102 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| TF 外推日志行 / 时钟回跳次数 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| 检测发布总条数 / 分类 | 118 / ELECTRIC 61，EXIT 13，VALVE 44 | 110 / ELECTRIC 65，EXIT 23，VALVE 22 | 131 / ELECTRIC 69，EXIT 13，VALVE 49 | 70 / ELECTRIC 24，EXIT 20，VALVE 26 |
| 有发布的图像帧 / 同帧多块次数 | 118 / 0 | 110 / 0 | 131 / 0 | 70 / 0 |
| B 开关启动日志 / 运行上下文 | 是 / 是 | 是 / 是 | 是 / 是 | 是 / 是 |
| 映射有效 / 无效 / 空 ID | 118 / 0 / 118 | 110 / 0 / 110 | 131 / 0 / 131 | 70 / 0 / 70 |
| 映射无效原因 | 0 | 0 | 0 | 0 |
| C 触发 / 开始确认 / 确认成功 | 4 / 6 / 2 | 3 / 4 / 3 | 4 / 6 / 2 | 3 / 4 / 3 |
| 空间匹配尝试条目及次数 | ELECTRIC#3 1，EXIT#1 4，VALVE#2 1 | ELECTRIC#2 1，EXIT#1 2，VALVE#3 1 | ELECTRIC#3 1，EXIT#1 4，VALVE#2 1 | ELECTRIC#3 1，EXIT#1 2，VALVE#2 1 |
| 达到 4 次上限的条目数 | 1 | 0 | 1 | 0 |
| images 文件数 / MiB | 118 / 0.342 | 110 / 0.331 | 131 / 0.378 | 70 / 0.211 |
| 普通前沿导航段数 | 5 | 5 | 5 | 3 |
| 低 V 时距目标 m，全部 TICK | n=120 · 0.005 / 0.314 / 0.779 / 1.048 / 1.29 | n=107 · 0.005 / 0.273 / 0.768 / 1.003 / 1.309 | n=137 · 0.005 / 0.371 / 0.692 / 1.22 / 1.25 | n=30 · 0.236 / 0.76 / 1.011 / 1.022 / 1.134 |
| 低 V 时距目标 m，满 5 s 后 | n=107 · 0.005 / 0.27 / 0.682 / 1.177 / 1.29 | n=93 · 0.005 / 0.258 / 0.662 / 0.989 / 1.309 | n=120 · 0.005 / 0.294 / 0.779 / 1.221 / 1.25 | n=14 · 0.236 / 0.45 / 0.708 / 0.904 / 0.999 |
| 满 5 s 的低 V TICK，距目标 <2 m / ≥2 m | 107 / 0 | 93 / 0 | 120 / 0 | 14 / 0 |
| 每段满 5 s 后首次低 V，距目标 m | n=5 · 0.041 / 0.538 / 0.884 / 0.972 / 1.29 | n=5 · 0.028 / 0.124 / 0.928 / 0.977 / 1.309 | n=5 · 0.005 / 0.1 / 0.571 / 0.927 / 1.25 | n=1 · 0.999 / 0.999 / 0.999 / 0.999 / 0.999 |
| 墙面目标发出 / 到达 / 拒绝 | 20 / 19 / 1 | 0 / 0 / 0 | 16 / 15 / 0 | 0 / 0 / 0 |
| 墙面目标拒绝原因 | sweep_failed 1 | 0 | 0 | 0 |
| 墙面总长 / 已看 / 放弃 / 剩余 m | 32.089 / 26.126 / 2.345 / 3.618 | 32.494 / 8.207 / 0 / 24.286 | 33.475 / 25.145 / 2.402 / 5.927 | 24.886 / 5.083 / 0 / 19.804 |
| 墙面选点计算耗时，墙钟 s | n=20 · 0.087 / 0.117 / 0.168 / 0.245 / 0.357 | 无样本 | n=16 · 0.095 / 0.126 / 0.164 / 0.259 / 0.35 | 无样本 |
| 墙面选点提交至返回，墙钟 s | n=20 · 0.198 / 0.198 / 0.201 / 0.399 / 0.402 | 无样本 | n=16 · 0.199 / 0.201 / 0.201 / 0.4 / 0.402 | 无样本 |
| 登记水平误差中位 / 最大 m | 0.034 / 0.05 | 0.024 / 0.064 | 0.033 / 0.039 | 0.023 / 0.031 |
| 多个登记最近邻指向同一真值牌 | 无 | 无 | 无 | 无 |
| 获得合格视角的牌数 / 场景牌数 | 3 / 3 | 1 / 3 | 3 / 3 | 3 / 3 |
| 证据 | [逐次指标](metrics/pilot_branch_baseline_01.json) · [离线真值](truth/pilot_branch_baseline_01.json) · [时钟与磁盘](runs/pilot_branch_baseline_01_monitor.json) · [运行结果](runs/pilot_branch_baseline_01/test_result.json) | [逐次指标](metrics/pilot_branch_proposed_01.json) · [离线真值](truth/pilot_branch_proposed_01.json) · [时钟与磁盘](runs/pilot_branch_proposed_01_monitor.json) · [运行结果](runs/pilot_branch_proposed_01/test_result.json) | [逐次指标](metrics/pilot_branch_baseline_02.json) · [离线真值](truth/pilot_branch_baseline_02.json) · [时钟与磁盘](runs/pilot_branch_baseline_02_monitor.json) · [运行结果](runs/pilot_branch_baseline_02/test_result.json) | [逐次指标](metrics/pilot_branch_proposed_02.json) · [离线真值](truth/pilot_branch_proposed_02.json) · [时钟与磁盘](runs/pilot_branch_proposed_02_monitor.json) · [运行结果](runs/pilot_branch_proposed_02/test_result.json) |

| Proposed 指标 | Proposed 1 | Proposed 2 |
| --- | --- | --- |
| 替代计算结果 | 0 | 0 |
| 替代计算原因 | 0 | 0 |
| 节流总次数 | 0 | 0 |
| 节流原因 | 0 | 0 |
| 切换请求 | 0 | 0 |
| 生效切换 | 0 | 0 |
| near_goal 作废结果 | 0 | 0 |
| 距目标 <2 m 时保持的策略调用（重建） | 32 | 6 |
| 其中当前增益也低于阈值 | 16 | 3 |
| 旧目标被正常选点再次选中 | 0 | 0 |

## loop

| 批次 | 运行 ID | 运行状态 |
| --- | --- | --- |
| Baseline 1 | pilot_loop_baseline_01 | 脚本通过 |
| Proposed 1 | pilot_loop_proposed_01 | 脚本通过 |
| Baseline 2 | pilot_loop_baseline_02 | 脚本通过 |
| Proposed 2 | pilot_loop_proposed_02 | 脚本通过 |

| 指标 | Baseline 1 | Proposed 1 | Baseline 2 | Proposed 2 |
| --- | --- | --- | --- | --- |
| 运行状态 | 脚本通过 | 脚本通过 | 脚本通过 | 脚本通过 |
| 结束原因 | all_required_ids_registered | all_required_ids_registered | time_budget | time_budget |
| 完成 / 已验证停稳 | 是 / 是 | 是 / 是 | 否 / 是 | 否 / 是 |
| 仿真秒 / 路程 m | 563.799 / 64.313 | 529.2 / 52.998 | 601.8 / 61.903 | 601.8 / 60.898 |
| 登记数 / 各类登记数与要求数 | 6 / ELECTRIC 2/2，EXIT 2/2，VALVE 2/2 | 6 / ELECTRIC 2/2，EXIT 2/2，VALVE 2/2 | 5 / ELECTRIC 1/2，EXIT 2/2，VALVE 2/2 | 5 / ELECTRIC 1/2，EXIT 2/2，VALVE 2/2 |
| 恢复 / 扫描失败 / 导航 102 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| TF 外推日志行 / 时钟回跳次数 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| 检测发布总条数 / 分类 | 242 / ELECTRIC 101，EXIT 57，VALVE 84 | 249 / ELECTRIC 93，EXIT 94，VALVE 62 | 266 / ELECTRIC 28，EXIT 98，VALVE 140 | 246 / ELECTRIC 38，EXIT 106，VALVE 102 |
| 有发布的图像帧 / 同帧多块次数 | 242 / 0 | 249 / 0 | 266 / 0 | 246 / 0 |
| B 开关启动日志 / 运行上下文 | 是 / 是 | 是 / 是 | 是 / 是 | 是 / 是 |
| 映射有效 / 无效 / 空 ID | 242 / 0 / 242 | 249 / 0 / 249 | 266 / 0 / 266 | 246 / 0 / 246 |
| 映射无效原因 | 0 | 0 | 0 | 0 |
| C 触发 / 开始确认 / 确认成功 | 7 / 9 / 6 | 6 / 7 / 6 | 7 / 10 / 5 | 6 / 7 / 5 |
| 空间匹配尝试条目及次数 | ELECTRIC#3 1，ELECTRIC#4 3，EXIT#1 2，EXIT#6 1，VALVE#2 1，VALVE#5 1 | ELECTRIC#3 1，ELECTRIC#5 1，EXIT#1 2，EXIT#4 1，VALVE#2 1，VALVE#6 1 | ELECTRIC#5 1，EXIT#1 2，EXIT#3 3，VALVE#2 3，VALVE#4 1 | ELECTRIC#5 1，EXIT#1 3，EXIT#4 1，VALVE#2 1，VALVE#3 1 |
| 达到 4 次上限的条目数 | 0 | 0 | 0 | 0 |
| images 文件数 / MiB | 242 / 0.653 | 249 / 0.637 | 266 / 0.769 | 246 / 0.708 |
| 普通前沿导航段数 | 5 | 7 | 7 | 8 |
| 低 V 时距目标 m，全部 TICK | n=84 · 0.006 / 0.113 / 0.478 / 1.203 / 3.056 | n=381 · 0.057 / 0.307 / 0.307 / 0.595 / 6.535 | n=348 · 0.034 / 0.552 / 2.542 / 5.35 / 10.846 | n=101 · 0.008 / 0.164 / 0.356 / 0.737 / 3.342 |
| 低 V 时距目标 m，满 5 s 后 | n=84 · 0.006 / 0.113 / 0.478 / 1.203 / 3.056 | n=377 · 0.057 / 0.307 / 0.307 / 0.564 / 6.165 | n=299 · 0.034 / 0.457 / 1.538 / 4.545 / 10.319 | n=99 · 0.008 / 0.163 / 0.34 / 0.68 / 3.161 |
| 满 5 s 的低 V TICK，距目标 <2 m / ≥2 m | 71 / 13 | 328 / 49 | 162 / 137 | 92 / 7 |
| 每段满 5 s 后首次低 V，距目标 m | n=5 · 0.61 / 0.612 / 0.707 / 1.152 / 3.056 | n=6 · 0.819 / 0.888 / 1.111 / 2.209 / 6.165 | n=7 · 0.619 / 0.687 / 0.735 / 3.089 / 10.319 | n=6 · 0.356 / 0.75 / 0.873 / 1.299 / 3.161 |
| 墙面目标发出 / 到达 / 拒绝 | 9 / 8 / 1 | 16 / 15 / 0 | 13 / 12 / 0 | 9 / 8 / 0 |
| 墙面目标拒绝原因 | navigation_timeout 1 | 0 | 0 | 0 |
| 墙面总长 / 已看 / 放弃 / 剩余 m | 62.421 / 25.439 / 1.698 / 35.284 | 64.012 / 23.041 / 0.924 / 40.046 | 70.401 / 28.282 / 1.988 / 40.131 | 73.325 / 19.542 / 1.696 / 52.087 |
| 墙面选点计算耗时，墙钟 s | n=9 · 2.099 / 2.115 / 2.153 / 2.234 / 2.275 | n=16 · 0.909 / 1.017 / 1.142 / 1.266 / 1.611 | n=13 · 0.046 / 1.729 / 1.945 / 2.001 / 2.43 | n=9 · 1.268 / 1.291 / 1.799 / 1.849 / 1.89 |
| 墙面选点提交至返回，墙钟 s | n=9 · 2.199 / 2.199 / 2.202 / 2.4 / 2.4 | n=16 · 0.999 / 1.199 / 1.2 / 1.399 / 1.8 | n=13 · 0.201 / 1.8 / 1.999 / 2.005 / 2.441 | n=9 · 1.398 / 1.401 / 1.804 / 2 / 2.001 |
| 登记水平误差中位 / 最大 m | 0.037 / 0.076 | 0.296 / 2.099 | 0.027 / 0.213 | 0.065 / 0.475 |
| 多个登记最近邻指向同一真值牌 | 无 | loop_sign_exit_00、loop_sign_valve_03 | 无 | 无 |
| 获得合格视角的牌数 / 场景牌数 | 4 / 6 | 0 / 6 | 2 / 6 | 2 / 6 |
| 证据 | [逐次指标](metrics/pilot_loop_baseline_01.json) · [离线真值](truth/pilot_loop_baseline_01.json) · [时钟与磁盘](runs/pilot_loop_baseline_01_monitor.json) · [运行结果](runs/pilot_loop_baseline_01/test_result.json) | [逐次指标](metrics/pilot_loop_proposed_01.json) · [离线真值](truth/pilot_loop_proposed_01.json) · [时钟与磁盘](runs/pilot_loop_proposed_01_monitor.json) · [运行结果](runs/pilot_loop_proposed_01/test_result.json) | [逐次指标](metrics/pilot_loop_baseline_02.json) · [离线真值](truth/pilot_loop_baseline_02.json) · [时钟与磁盘](runs/pilot_loop_baseline_02_monitor.json) · [运行结果](runs/pilot_loop_baseline_02/test_result.json) | [逐次指标](metrics/pilot_loop_proposed_02.json) · [离线真值](truth/pilot_loop_proposed_02.json) · [时钟与磁盘](runs/pilot_loop_proposed_02_monitor.json) · [运行结果](runs/pilot_loop_proposed_02/test_result.json) |

| Proposed 指标 | Proposed 1 | Proposed 2 |
| --- | --- | --- |
| 替代计算结果 | switched 1 | switched 1 |
| 替代计算原因 | switch_applied 1 | switch_applied 1 |
| 节流总次数 | 0 | 0 |
| 节流原因 | 0 | 0 |
| 切换请求 | 1 | 1 |
| 生效切换 | 1 | 1 |
| near_goal 作废结果 | 0 | 0 |
| 距目标 <2 m 时保持的策略调用（重建） | 57 | 19 |
| 其中当前增益也低于阈值 | 51 | 10 |
| 旧目标被正常选点再次选中 | 0 | 0 |

### 生效切换明细

| 运行 | 生效时刻 s | 旧 / 新目标 | V / 替代预期 m² | 请求 / 生效时机器人距旧目标 m | 新旧目标间距 m | 旧目标后续重选 | 新目标后续到达 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| pilot_loop_proposed_01 | 246 | frontier_40_1 / proposed_41_243 | 0.23 / 0.375 | 2.429 / 2.289 | 5.902 | 否 | 否 |
| pilot_loop_proposed_02 | 228 | frontier_38_1 / proposed_39_224 | 0.208 / 0.525 | 2.617 / 2.445 | 7.267 | 否 | 是 |
