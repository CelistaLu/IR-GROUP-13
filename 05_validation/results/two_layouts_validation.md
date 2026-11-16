# 两张环形布局的 Frontier 验证

日期：2026-11-14（Europe/London）。本轮按用户要求，用其余两张地图验证现有共享 Frontier，在 Gazebo / RViz 展示探索过程，并更新本轮工作日志。

两张地图的可达中心区域均达到 100% 已知，全部导航目标成功；仍不能宣称每个室内栅格都已知。带障碍物地图在 6 次补扫上限处结束，残余未知主要贴近障碍物。最明显的问题是补扫收益小、跨地图折返距离长。

## 条件与统计口径

- 场景：`underground_loop.sdf.xacro` 和 `underground_loop_obstacles.sdf.xacro`。前者已有 21 面墙和 2 个设备；后者增加 17 个碰撞模型，共 40 个，包括路障面板/立柱、管道和碎石。
- 均从 world `(-4.5, 0)`、初始朝向 0 开始在线 SLAM；未向探索器输入预建地图、场景真值或目标 ID。
- 同一份探索代码、共享参数和 Nav2 配置；600 秒墙钟上限、60 秒单目标上限。运行后逐项比较 `shared_frontier_settings`、预算和目标时限，完全一致。ROS 域 97/98 与 Gazebo 分区仅用于隔离仿真。
- 当前轮未调优探索算法，未实现目标检测、独立任务状态机或两种策略。评估器与启动/显示辅助配置是本轮新增内容。
- 每张地图只运行一次，没有显式固定仿真随机种子。这是跨布局预验证，不是 Baseline/Proposed 正式统计对比，也没有同地图旧版配对结果，不能据此声称重复路线相对旧版下降。
- 覆盖率采用 0.05 m 参考栅格：封闭环境内、与出生点连通的地面区域，排除全部静态碰撞物及中心封闭岛；“可达中心”再按 0.23 m 通行间距过滤。已知包括 SLAM 自由格与占据格，覆盖率不等于分类准确率，也不要求机器人走过每个格子。
- map/world 使用已知出生点固定平移，无事后拟合配准。位姿与 Gazebo 真值按仿真时间最近邻匹配，最大允许差 0.3 s；RMSE 包含采样时间匹配误差。安全间距为真值采样点到静态障碍物的中心距离，不是连续车体扫掠碰撞证明。

代码与参数快照、SHA256 及验证条件见 [two_layouts_inputs](two_layouts_inputs/)、[protocol.json](two_layouts_inputs/protocol.json)。复现命令见 [Frontier README](../../03_src/frontiers/README.md)。

## 结果

| 指标 | 环形地图 | 带障碍物环形地图 |
|---|---:|---:|
| 参考室内地面面积 | 68.860 m² | 66.915 m² |
| 可达中心区域面积 | 55.530 m² | 49.9025 m² |
| 室内已知覆盖率 | 99.9637% | 99.0996% |
| 可达中心已知覆盖率 | 100% | 100% |
| 室内残余未知 | 0.0250 m² | 0.6025 m² |
| 到停止判断的墙钟时间 | 235.59 s | 368.89 s |
| 里程计行程 | 43.13 m | 84.19 m |
| 导航目标成功 / 发出 | 13 / 13 | 18 / 18 |
| 常规 / 补扫目标 | 12 / 1 | 12 / 6 |
| 导航失败 / 取消 / 活动目标重叠 | 0 / 0 / 0 | 0 / 0 / 0 |
| 再次经过栅格的路线占比 | 18.08% | 42.13% |
| 常规低收益到访（<0.12 m²） | 2 | 0 |
| 匹配真值位姿样本 | 233 | 367 |
| 位姿 RMSE | 5.02 cm | 4.48 cm |
| 真值采样最小中心障碍间距 | 27.91 cm | 27.79 cm |
| 真值样本中低于 23 cm 的比例 | 0% | 0% |
| 结束后线速度、角速度 | 均为 0 | 均为 0 |
| 停止原因 | `frontiers_exhausted_after_cleanup` | `cleanup_attempt_limit` |

重复路线口径：1 Hz SLAM 轨迹插值，在 0.25 m 格内，距离上一次进入至少 5 秒后再次进入的路程占比；包含必要回程，不等同于无效率。两张地图布局不同，不能直接把 18.08% 与 42.13% 当成算法改进前后的比较。

![环形地图覆盖与轨迹](loop_validation/final_layout.png)

![带障碍物地图覆盖与轨迹](obstacles_validation/final_layout.png)

蓝色区域为参考地面中的已知格，橙色为残余未知，灰色为场景碰撞物；蓝线为 SLAM 轨迹。图中的墙体来自离线参考几何，不是 SLAM 墙面精度图。

## 补扫代价与发现

| 同次运行的补扫前后变化 | 环形地图 | 带障碍物环形地图 |
|---|---:|---:|
| 补扫前室内覆盖率 | 99.9564% | 98.6102% |
| 补扫后室内覆盖率 | 99.9637% | 99.0996% |
| 覆盖率提升 | 0.0073 个百分点 | 0.4894 个百分点 |
| 未知面积减少 | 0.0050 m² | 0.3275 m² |
| 额外里程 | 12.03 m | 33.27 m |
| 补扫开始至停止额外时间 | 45.32 s | 144.84 s |

环形地图为了极少的信息增益走了约 12 米。带障碍物地图补扫减少约 35.2% 的剩余未知，但增加约 33 米，包含两次长距离折返。当前评分只在剩余候选间排序，即使绝对信息收益很低，仍可能执行远距离补扫。这是本轮观察到的效率缺口；未在验证中临时改参数。

环形地图残余未知均距离设备边界不足 1 cm；障碍物地图约 94.6% 的残余未知距障碍物不超过 10 cm，最大约 12.0 cm。两者均无可达中心区域未知格。贴墙差异会受栅格化、固定对齐和 SLAM 墙线误差影响，不能把继续贴近障碍物或强行填图当成解决方法。

助手建议下一轮研究“最低预期增益 / 额外路程”门槛与补扫总行程预算，并保持两种未来策略共用。具体阈值应先做预实验，再冻结；用户尚未决定本轮之后的开发事项。

## 导航与日志异常

两个运行的实际参数服务均确认 `use_sim_time=true`、`restamp_tf=true`、`transform_timeout=2.0`、`transform_publish_period=0.02`。从首次 `Begin navigating` 起至日志截取，没有 TF 外推错误行；启动期均有 7 条等待 TF 信息，不能把完整启动日志说成没有 TF 提示。

导航目标虽全部成功，日志并非完全无异常：环形地图记录了 600 条 `worldToMap failed`，障碍物地图记录了 3800 条，并有一次 `Failed to create a plan from potential`。它们未导致最终目标失败；地图扩展与规划器边界处理值得后续单独排查，本轮不据此断言根因。原始日志与分类统计均保留。启动期另有 RViz 着色器提示，但本轮实际观察到地图、导航路径和 Gazebo 场景正常显示。

## 检查与证据

原有 26 项检查和新增 4 项布局几何检查，共 30 项通过。新增检查覆盖：中心封闭岛排除、实际地图设备占据、全部碰撞模型计入、水平管道投影尺寸。残余区域统计加入后，4 项布局检查再次通过。未把本机 Gazebo 仿真写成实体机器人测试。

- 环形地图：[原始运行](loop_validation/run.json)、[评估 JSON](loop_validation/final_layout_evaluation.json)、[补扫前评估](loop_validation/pre_cleanup_layout_evaluation.json)、[真值](loop_validation_truth.jsonl)、[实际 TF 参数](loop_validation/tf_parameters.json)、[停止速度](loop_validation/stopped_velocity.json)、[导航日志](loop_validation/scene.log)、[异常统计](loop_validation/scene_diagnostics.json)。
- 带障碍物地图：[原始运行](obstacles_validation/run.json)、[评估 JSON](obstacles_validation/final_layout_evaluation.json)、[补扫前评估](obstacles_validation/pre_cleanup_layout_evaluation.json)、[真值](obstacles_validation_truth.jsonl)、[实际 TF 参数](obstacles_validation/tf_parameters.json)、[停止速度](obstacles_validation/stopped_velocity.json)、[导航日志](obstacles_validation/scene.log)、[异常统计](obstacles_validation/scene_diagnostics.json)。
- 新增 [通用评估器](../../03_src/frontiers/evaluate_layout.py)、[几何检查](../../03_src/frontiers/test_layout_evaluation.py)、[布局启动脚本](../../03_src/frontiers/start_layout_test.sh)、[RViz 配置](../../04_config/loop_validation.rviz)。

本轮已关闭第一张地图，保留第二张地图的 Gazebo / RViz；探索器已结束，机器人速度为零，真值记录已停止。
