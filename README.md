# C 部分工作区：探索与任务控制

依据 Group 13 Proposal 中 C 的分工建立。目标登记模块已加入独立 Python 实现和模拟用例；Frontier 模块已加入在线 SLAM 地图提取与 Nav2 Baseline 测试入口。独立任务状态机与两种策略模块仍为工作骨架，视觉接口待协商。目录安排是工作建议，原始任务依据见 00_reference/Group_13_Proposal.docx。

## 负责范围
- Frontier 提取与选择。
- Baseline 和 Proposed 两种探索策略。
- 目标确认状态控制及探索目标暂停/恢复。
- 目标登记、ID 去重与任务完成判断。
- 终止条件、传感器/TF 异常恢复、确认重试与冷却。
- 自己模块的代码、配置、验证和报告；参与配对实验及队友互审。

## 目录导航
| 目录 | 用途 |
| --- | --- |
| 00_reference | 原始 proposal 副本 |
| 01_planning | 工作清单、状态机草案与决策记录 |
| 02_interfaces | 与 A/B/D 协商消息、坐标系、时间戳及责任边界 |
| 03_src | 按职责划分的实现位置 |
| 04_config | 参数清单、试运行及冻结配置 |
| 05_validation | 单模块与集成验证用例、验证证据 |
| 06_experiments | 配对实验索引、运行记录、日志 |
| 07_report | C 部分报告提纲和图表 |
| 08_handover | 交付、复现与互审清单 |

## 目前任务进度
目标检测模块：纯python模拟，待确认

Frontier：已完成，三张地图gezebo扫描率百分之百

任务状态机：已完成，60项模拟事件测试，未接Ros

baseline策略：完成

Proposed策略：未完成待讨论

状态机ROS节点：未开始

35次配对实验：未开始


## 建议推进顺序
1. 阅读 01_planning/task_checklist.md，与队友填写 02_interfaces/interface_contract.md。
2. 确定语言、ROS 2 包名及消息格式，再将 03_src 模块落入正式 ROS 2 包；当前目录还不能用 colcon 构建。
3. 完成单目标 MVP，再接入多目标与策略切换。
4. 完成验证和 pilots 后冻结参数，再参与正式配对实验。
5. 记录失败与未达到的阈值，整理报告和交接资料。

项目技术背景：ROS 2 Jazzy、Gazebo Harmonic、slam_toolbox、Nav2。这里没有安装环境或擅自选定消息/topic 名称。

## 持续工作进度

[工作进度文档](01_planning/work_progress.md)按功能记录每轮工作的推进内容、用户思路、实际难点、下一步计划，以及使用的技术和结果证据。
维护提示词见项目根目录 [AGENTS.md](../AGENTS.md)。仅在用户明确说“更新任务文档”时更新，且只记录当前这一轮提示词与对应工作；不自动记录、不回填其他轮次。保留已有历史并区分用户意图与助手建议。



## 新堵塞地图测试数据

2026-11-18 两轮后台测试及失败分析已归档，见 [测试报告](05_validation/results/blocked_headless_validation.md)。首轮可达覆盖 41.30%，同参数复测 100%；不能据一次成功认定稳定通过。
