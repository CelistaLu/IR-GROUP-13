# C 部分总览：探索与任务控制

负责人：Yutian Wu（Group 13，成员 C）。更新日期：2026-11-16。

本文件汇总三件事：我要做什么和做到了哪里、代码思路和仿真参数、测试结果。
目录说明见 [README.md](README.md)。所有数值都是预实验默认值，**尚未冻结**。

## 1. 工作范围与完成情况

Proposal 中 C 的职责：frontier 探索、两种策略、确认状态控制、目标登记、终止与恢复。

| 工作 | 状态 | 验证方式 | 位置 |
| --- | --- | --- | --- |
| Frontier 提取、评分、补扫 | 完成 | Gazebo 仿真三张地图 + 41 项单元测试 | [03_src/frontiers](03_src/frontiers) |
| 目标登记（按 ID 去重、完成判断） | 完成，待改为文字 ID | 9 项单元测试 + 模拟流程 | [03_src/target_register](03_src/target_register) |
| 任务状态机核心 | 逻辑完成，未接 ROS | 60 项模拟事件测试 | [03_src/mission_control](03_src/mission_control) |
| Baseline 策略 | 完成 | 同上 | [strategies.py](03_src/mission_control/strategies.py) |
| Proposed 策略 | 未开始，规则已讨论 | 无 | 无 |
| 状态机的 ROS 节点（接 Nav2、接 B 的消息） | 未开始 | 无 | 无 |
| 到达后的相机扫描、多帧确认的执行 | 未开始 | 无 | 无 |
| 故障恢复的 ROS 实现 | 未开始（逻辑在状态机内） | 无 | 无 |
| 单目标 MVP | 未开始，依赖牌子识别 | 无 | 无 |
| 36 次配对实验 | 未开始 | 无 | 无 |

需要与队友对齐的事项：

- 登记模块目前只接受非负整数 ID；B 的接口（`MappedObservation.target_id`）是文字 ID。
- 探索是在本目录的 Nav2/SLAM 配置上验证的，尚未在 B 的集成启动（自写里程计）上复测。
- 环形与堵塞布局每类牌子有两块，区分同类牌子的规则未定。

## 2. 代码思路与仿真参数

### 2.1 整体思路

三层结构，从下到上：

1. **选点（`FrontierSelector`）**：从在线 SLAM 地图里找“已知空地”与“未知区域”的交界，生成候选目标点，按“能看到的未知面积 ÷ 路程”打分。两种策略共用同一个选择器和同一套参数。
2. **状态机（`MissionMachine`）**：不依赖 ROS 的纯 Python。输入一个事件，输出新状态和要执行的动作。时间由事件携带，不读系统时钟，因此测试可重复。
3. **策略（`Strategy.reassess`）**：只在“正在前往目标”时被调用，回答“保持”或“换目标”。Baseline 永远保持。这是两种策略唯一的差别。

运行时不读取仿真真值；真值只用于事后评估。

### 2.2 选点

- 只在机器人可通行的连通区域内找边界，候选点离障碍物至少 0.23 m。
- 信息量：从候选点发出 72 条射线，统计 1.5 m 内、未被已知障碍挡住的未知格面积。
- 评分：`信息量 / (1 + 0.5 × 路程) / (1 + 3 × 附近到访次数)`。
- 到访记忆：到达后比较前后地图，记录实际新增的已知面积；同一地点两次低收益后不再选。地图在该处有明显更新时才解除记忆，不按时间遗忘。
- 补扫：常规边界耗尽后，从安全空地观察贴墙的残余未知格。附近优先，有次数、无收益次数、路程三重上限。

### 2.3 状态机

状态：`INIT → EXPLORE → VIEWPOINT_SWEEP → EXPLORE`，途中发现牌子则 `→ CONFIRM → RESUME`，故障进入 `HALT_RECOVER`，终态为 `COMPLETED` 或 `TERMINATED`。

事件优先级（高到低）：预算用尽或不可恢复故障 > 传感器/TF 过期 > 全部 ID 已登记 > 新候选牌子 > 导航结果 > 换目标评估。

关键规则：

- 发现候选牌子后，先取消导航并等到取消确认，才开始确认计时。
- 已登记、等待登记回执、冷却中的 ID 不触发确认。
- 确认和扫描期间不做换目标评估。
- 扫描被牌子打断时，确认结束后在原地重新扫描一次。
- 导航失败或超时直接重新选点，不占用故障恢复次数。
- 确认期间传感器过期，恢复后计一次确认失败。
- 探索耗尽但牌子未找齐，记为未完成。

完整转换表见 [mission_control/README.md](03_src/mission_control/README.md)。

### 2.4 参数

选点（[frontier_selector.py](03_src/frontiers/frontier_selector.py)）：

| 参数 | 数值 |
| --- | --- |
| 通行安全距离 | 0.23 m |
| 补扫点安全距离 | 0.35 m |
| 最近目标距离、候选点间距 | 0.65 m |
| 信息量计算半径 | 1.5 m |
| 最低信息量 | 0.12 m² |
| 同一地点低收益到访上限 | 2 次 |
| 失败或已访问目标冷却 | 30 s |
| 补扫次数上限 / 连续无收益上限 | 6 次 / 2 次 |
| 顺路补扫上限 | 2 次 |
| 低收益补扫最远路程 / 贴墙补扫总路程 | 4 m / 10 m |

状态机（[state_machine.py](03_src/mission_control/state_machine.py) 的 `Config`）：

| 参数 | 数值 |
| --- | --- |
| 任务总预算 | 600 s |
| 单次导航 / 扫描 / 确认时限 | 60 s / 15 s / 10 s |
| 取消等待 / 选点等待 / 故障恢复时限 | 5 s / 10 s / 20 s |
| 停滞时限 | 120 s |
| 确认失败冷却 | 前 2 次各 10 s，第 3 次起每次 60 s |
| 无目标复查 | 3 次，间隔 2 s |
| 故障恢复次数 | 全程 3 次 |
| 最小保持时间 / 换目标评估间隔 | 5 s / 1 s |

仿真与导航（[04_config/frontier_nav_tf.yaml](04_config/frontier_nav_tf.yaml)）：

| 参数 | 数值 |
| --- | --- |
| 环境 | ROS 2 Jazzy、Gazebo、slam_toolbox、Nav2 |
| 地图分辨率 | 0.05 m |
| 到达容差 | 位置 0.25 m，朝向 0.25 rad |
| 机器人半径 / 膨胀半径 | 0.22 m / 0.7 m |
| slam_toolbox | `restamp_tf: true`，`transform_timeout: 2.0` |
| 探索验证的运行预算 / 目标时限 | 600 s / 60 s |
| 数据过期判定（探索验证程序） | 激光 5 s、地图 15 s、定位 2 s |
| 登记所需有效检测次数 | 3 次（示例值） |

## 3. 测试结果

### 3.1 单元测试（2026-11-16 重新运行）

| 模块 | 结果 | 命令 |
| --- | --- | --- |
| frontiers | 41 项通过 | `python3 -m unittest discover -s 03_src/frontiers -p 'test_*.py'` |
| target_register | 9 项通过 | `python3 -m unittest discover -s 03_src/target_register -p 'test_*.py'` |
| mission_control | 60 项通过 | `python3 -m unittest discover -s 03_src/mission_control -p 'test_*.py'` |

frontiers 的测试需要 NumPy 和 SciPy。状态机和登记模块的测试只用模拟数据，通过不代表 ROS 集成成功。

### 3.2 Frontier 探索仿真

每张地图从出生点自主运行一次，未固定随机种子，属于预实验的描述性结果。

“可达区域覆盖率”指机器人中心能到达的区域中已被建图的比例；“室内覆盖率”还包括贴墙的地面。

| 指标 | 分支地图 | 环形地图 | 带障碍物环形地图 |
| --- | ---: | ---: | ---: |
| 可达区域覆盖率 | 100% | 100% | 100% |
| 室内覆盖率 | 98.61% | 99.71% | 99.41% |
| 导航成功 / 发出 | 9 / 9 | 14 / 14 | 16 / 16 |
| 总行程 | 20.68 m | 41.99 m | 56.24 m |
| 用时 | 约 147 s | 约 223 s | 约 271 s |
| 定位 RMSE（对比真值） | 未在该次报告 | 3.74 cm | 3.23 cm |
| 离障碍物最小中心距离 | 约 37.9 cm（补扫对照测试） | 28.22 cm | 32.37 cm |
| 结束后速度 | 0 | 0 | 0 |

说明：

- 环形和障碍物地图用的是最新版本（带补扫成本限制）。分支地图的数字来自上一个版本，尚未用最新版本复测。
- 残余未知区域都贴近墙面或障碍物边缘，没有宣称每个栅格都已知。
- 堵塞布局（`underground_blocked`）尚未测试。

### 3.3 开发过程中解决的问题

| 问题 | 处理 | 结果 |
| --- | --- | --- |
| 墙边细小未知区形成伪边界 | 加入墙体安全距离过滤 | 首轮 19 个目标中 14 成功、4 失败、1 超时 |
| TF 时间戳滞后（最大约 1.47 s）导致导航失败 | `restamp_tf` + 2 s 有效期余量 | 18 / 18 成功，TF 错误 0 次 |
| 重复访问和起点停滞 | 多接近点、局部未知面积评分、带地图证据的访问记忆 | 行程 42.88 m → 21.20 m，重复路段 64% → 26% |
| 贴墙区域覆盖不足 | 从安全空地补扫 | 室内覆盖 97.98% → 98.61% |
| 补扫折返过长 | 附近优先、成本限制 | 障碍物图补扫行程 33.27 m → 6.02 m |

各轮的完整报告和失败记录都保留在 [05_validation/results](05_validation/results)：

- [首轮 Frontier 验证](05_validation/results/frontier_validation.md)
- [TF 修复](05_validation/results/tf_fix_validation.md)
- [共用 Frontier 优化](05_validation/results/shared_frontier_validation.md)
- [补扫](05_validation/results/cleanup_validation.md)
- [两张布局验证](05_validation/results/two_layouts_validation.md)
- [补扫效率](05_validation/results/cleanup_efficiency_validation.md)
- [补扫成本限制（最新）](05_validation/results/bounded_cleanup_validation.md)
- [目标登记验证](05_validation/results/target_register_validation.md)

上传的日志中，本机用户目录路径已替换为 `/home/user`，其余内容未改动。

### 3.4 尚未验证

- 牌子识别、确认、登记的端到端流程。
- 状态机在 ROS 和 Gazebo 中的运行。
- Proposed 策略，以及两种策略的对比。
- 在 B 的自写里程计上运行探索。
- 实体机器人。
