# 分支地图 SLAM 参数与导航 TF 失败对比

日期：2026-11-26（Europe/London）。本实验是同一 B 轮式里程计链路下的描述性预实验；每组 3 次正式运行，另各 1 次诊断运行。随机种子不受控，不进行统计显著性检验。

## 1. 实验条件、版本与重编检查

仅通过 `scripts/rebuild.sh` 重编 `g13_mission`。36 个安装源码/数据文件与源文件逐一 SHA256 一致，无多余安装 Python 文件。四组测试为 **60 + 41 + 16 + 42 = 159 项通过，0 失败、0 跳过**，全部通过后才启动仿真。详见 [构建日志](build.log)、[安装逐文件核对](installed_files.json)、[测试结果](unit_suites.json)。

B 使用现有 11-24 工作区 `f688e69248e4e1028f13c06395b59ae8b329467d`；仿真使用该快照内 A 的 `members/sheng_lin/simulation` 资产。A 视觉副本版本为 `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`，本次无检测，未启动视觉节点。C 为 11-26“确认后才建立实例”的本地源码，逐文件散列在 [provenance.json](provenance.json)，未创建提交。

固定条件：branch、Baseline、trust_id、原 `config/mission.yaml` 默认值、B 轮式里程计、无头运行。每次独立 ROS domain，按 default/restamp 交替；两个条件都显式传 `--slam-params-file`。原运行脚本仅增加 `--log-root`，默认目录不变，见 [脚本差异](run_live_test.diff)。诊断订阅器仅在额外诊断运行中启动。

| 条件 | 文件 | restamp_tf | transform_timeout | SHA256 |
| --- | --- | --- | --- | --- |
| default | [原样副本](inputs/slam_b_default.yaml) | 文件未声明；读回 false | 0.2 | 82a98a92d71f0b91265bfcef85ce75e9384e2bda36c9005257d8f49fc3908027 |
| restamp | [两项覆盖](inputs/slam_restamp.yaml) | true | 2.0 | 53a662cf41d05df9b22d42d92d7c8ea1f54333f0fd77a31f79101f1dee70ab5c |

两文件的完整差异如下；YAML 语义比较确认仅这两项不同。map_update_interval=1.0、minimum_time_interval=0.1、transform_publish_period=0.02 等均未改变。

```diff
--- inputs/slam_b_default.yaml
+++ inputs/slam_restamp.yaml
@@ -15,7 +15,8 @@
     minimum_travel_heading: 0.05
     transform_publish_period: 0.02
     map_update_interval: 1.0
-    transform_timeout: 0.2
+    restamp_tf: true
+    transform_timeout: 2.0
     tf_buffer_duration: 30.0
     throttle_scans: 1
     do_loop_closing: true
```

| 顺序 | 运行 | 用途 | 实际 restamp_tf | 实际 timeout | 参数有效 |
| --- | --- | --- | --- | --- | --- |
| 1 | [tf_default_01](tf_default_01/experiment_check.json) | 正式 | false | 0.2 | 是 |
| 2 | [tf_restamp_01](tf_restamp_01/experiment_check.json) | 正式 | true | 2.0 | 是 |
| 3 | [tf_default_02](tf_default_02/experiment_check.json) | 正式 | false | 0.2 | 是 |
| 4 | [tf_restamp_02](tf_restamp_02/experiment_check.json) | 正式 | true | 2.0 | 是 |
| 5 | [tf_default_03](tf_default_03/experiment_check.json) | 正式 | false | 0.2 | 是 |
| 6 | [tf_restamp_03](tf_restamp_03/experiment_check.json) | 正式 | true | 2.0 | 是 |
| 7 | [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | 诊断，不纳入汇总 | false | 0.2 | 是 |
| 8 | [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | 诊断，不纳入汇总 | true | 2.0 | 是 |

每次原始参数读回文件为对应日志目录的 `selected_actual_params.json`。C 的 `run_context.json` SLAM 哈希与 B 记录器元数据逐次核对；命令与顺序见 [run_order.jsonl](run_order.jsonl)。

世界、导航参数、定位参数和清单的 B 元数据哈希跨运行一致。生成的机器人 SDF 原始哈希含每次临时文件路径，因此会不同；[离线重放检查](robot_hash_replay/result.json)与[差异](robot_hash_replay/generated_robot.diff)验证了相同输入在不同目录展开时仅 xacro 注释改变，去除注释后的 XML 相同。所有 A/B 源文件均未改变。

## 2. 每次运行结果与正式运行汇总

所有时间为任务启动至结果保存的仿真秒；距离为 B 轮式里程计累计值。成功/中止/主动取消按 NavigateToPose 终态计数，旋转扫描不计入导航目标数。`102` 是中止数的子集；主动取消不混入错误中止率。

| 运行 | 结束原因 | 验证停稳 | 时间 s | 距离 m | 发出 | 成功 | 中止（错误码） | 主动取消 | 恢复次数 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | exploration_exhausted_incomplete | 是 | 125.400 | 17.241 | 6 | 5 | 0 (无) | 1 | 2 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | exploration_exhausted_incomplete | 是 | 112.800 | 15.604 | 6 | 4 | 2 ({'102': 2}) | 0 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | recovery_limit | 是 | 112.200 | 15.358 | 8 | 4 | 4 ({'102': 4}) | 0 | 4 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | recovery_limit | 是 | 120.798 | 6.653 | 4 | 3 | 1 ({'102': 1}) | 0 | 4 |
| [tf_default_03](tf_default_03/experiment_check.json) | exploration_exhausted_incomplete | 是 | 121.800 | 14.024 | 6 | 4 | 2 ({'102': 2}) | 0 | 3 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | exploration_exhausted_incomplete | 是 | 110.400 | 14.365 | 7 | 4 | 3 ({'102': 3}) | 0 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | exploration_exhausted_incomplete | 是 | 121.200 | 15.302 | 7 | 5 | 2 ({'102': 2}) | 0 | 2 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | exploration_exhausted_incomplete | 是 | 200.400 | 19.898 | 7 | 7 | 0 (无) | 0 | 0 |

`exploration_exhausted_incomplete` 是无检测探索的预期终止；`recovery_limit` 是实际任务失败，仍作为有效实验结果纳入。C 原始输出保留在 `C_Exploration_Mission/results/<run_id>/`。

| 运行 | 室内已知格 % | 可达中心 % | future 日志条数 | past 日志条数 | data too old 条数 |
| --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | 99.915 | 100.000 | 0 | 0 | 1 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | 99.659 | 100.000 | 2 | 4 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | 99.051 | 100.000 | 4 | 0 | 0 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | 94.280 | 98.143 | 1 | 4 | 0 |
| [tf_default_03](tf_default_03/experiment_check.json) | 99.440 | 100.000 | 2 | 0 | 0 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | 99.598 | 100.000 | 3 | 4 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | 99.866 | 100.000 | 2 | 0 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | 99.769 | 100.000 | 0 | 3 | 0 |

覆盖率复用 `03_src/frontiers/evaluate_coverage.py`，与 11-24 的 `c_branch_b_default_06` 完全相同：参考栅格 0.05 m、可达中心距墙至少 0.23 m、固定出生点坐标对齐；仅运行结束后读取墙体几何。每次的 `final_coverage.json/png` 与 `coverage_evaluation.log` 已保存。

正式运行的 **中位数 [最小值, 最大值]**（每组 n=3；诊断运行不纳入）：

| 指标 | default | restamp |
| --- | --- | --- |
| 仿真用时 s | 121.800 [112.200, 125.400] | 112.800 [110.400, 120.798] |
| 距离 m | 15.358 [14.024, 17.241] | 14.365 [6.653, 15.604] |
| 发出目标数 | 6.000 [6.000, 8.000] | 6.000 [4.000, 7.000] |
| 成功目标数 | 4.000 [4.000, 5.000] | 4.000 [3.000, 4.000] |
| 中止目标数 | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| 102 中止数 | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| 主动取消数 | 0.000 [0.000, 1.000] | 0.000 [0.000, 0.000] |
| future 日志条数 | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| past 日志条数 | 0.000 [0.000, 0.000] | 4.000 [4.000, 4.000] |
| data too old 条数 | 0.000 [0.000, 1.000] | 0.000 [0.000, 0.000] |
| 室内已知格 % | 99.440 [99.051, 99.915] | 99.598 [94.280, 99.659] |
| 可达中心 % | 100.000 [100.000, 100.000] | 100.000 [98.143, 100.000] |
| B 位姿总行数 | 3470.000 [3206.000, 3584.000] | 3291.000 [3225.000, 3516.000] |
| B 地图位姿无效总行数 | 172.000 [160.000, 230.000] | 70.000 [65.000, 70.000] |
| 任务窗口地图位姿无效率 % | 4.848 [4.421, 7.125] | 0.328 [0.192, 0.359] |
| 恢复次数 | 3.000 [2.000, 4.000] | 0.000 [0.000, 4.000] |

| 条件 | 正式运行数 | 发出/成功/中止/主动取消 | 102 / 未主动取消的终态目标 |
| --- | --- | --- | --- |
| default | 3 | 20/13/6/1 | 6/19 |
| restamp | 3 | 17/11/6/0 | 6/17 |

一个运行内的目标并非独立样本，路线也会因失败/恢复而改变；汇总目标比例仅描述本次运行，不作为统计检验。

## 3. TF 日志：按节点与方向计数，以及每次时间差

以下按原始日志行计数，不把“无法转换目标位姿”等后续消息再算作一次 102 中止。启动等待也可能以 INFO 输出 `tf error`，会保留并在明细中标记阶段；因此 past 总数不等于任务期间导航失败数。

| 节点:类型 | default 正式合计 | restamp 正式合计 | default 诊断 | restamp 诊断 |
| --- | --- | --- | --- | --- |
| controller_server:age_detail | 1 | 0 | 0 | 0 |
| controller_server:data_too_old | 1 | 0 | 0 | 0 |
| controller_server:frame_missing | 13 | 4 | 2 | 3 |
| controller_server:future | 6 | 6 | 2 | 0 |
| controller_server:goal_transform_failed | 6 | 6 | 2 | 0 |
| controller_server:other_tf | 1 | 0 | 0 | 0 |
| planner_server:past | 0 | 12 | 0 | 3 |

| 运行:行号 | 节点 | 方向/级别 | 阶段 | 请求时间 s | 最新/最早 TF s | 时间差 ms | 查询帧 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01:367](tf_default_01/launch.log) | controller_server | age_detail/ERROR | 任务中 | 47.802000 | 45.800000 | 2002.000 | 见相邻原始日志 |
| [tf_restamp_01:260](tf_restamp_01/launch.log) | planner_server | past/INFO | 启动前 | 0.504000 | 2.219000 | 1715.000 | base_link → map |
| [tf_restamp_01:262](tf_restamp_01/launch.log) | planner_server | past/INFO | 启动前 | 1.008000 | 2.219000 | 1211.000 | base_link → map |
| [tf_restamp_01:263](tf_restamp_01/launch.log) | planner_server | past/INFO | 启动前 | 1.512000 | 2.219000 | 707.000 | base_link → map |
| [tf_restamp_01:264](tf_restamp_01/launch.log) | planner_server | past/INFO | 启动前 | 2.016000 | 2.219000 | 203.000 | base_link → map |
| [tf_restamp_01:339](tf_restamp_01/launch.log) | controller_server | future/ERROR | 任务中 | 27.180000 | 27.158000 | 22.000 | map → odom |
| [tf_restamp_01:377](tf_restamp_01/launch.log) | controller_server | future/ERROR | 任务中 | 59.436000 | 59.414000 | 22.000 | map → odom |
| [tf_default_02:322](tf_default_02/launch.log) | controller_server | future/ERROR | 任务中 | 16.236000 | 16.202000 | 34.000 | map → odom |
| [tf_default_02:360](tf_default_02/launch.log) | controller_server | future/ERROR | 任务中 | 48.420000 | 48.401000 | 19.000 | map → odom |
| [tf_default_02:403](tf_default_02/launch.log) | controller_server | future/ERROR | 任务中 | 80.856000 | 80.801000 | 55.000 | map → odom |
| [tf_default_02:440](tf_default_02/launch.log) | controller_server | future/ERROR | 任务中 | 113.004000 | 113.000000 | 4.000 | map → odom |
| [tf_restamp_02:260](tf_restamp_02/launch.log) | planner_server | past/INFO | 启动前 | 0.540000 | 2.222000 | 1682.000 | base_link → map |
| [tf_restamp_02:261](tf_restamp_02/launch.log) | planner_server | past/INFO | 启动前 | 1.044000 | 2.222000 | 1178.000 | base_link → map |
| [tf_restamp_02:262](tf_restamp_02/launch.log) | planner_server | past/INFO | 启动前 | 1.548000 | 2.222000 | 674.000 | base_link → map |
| [tf_restamp_02:263](tf_restamp_02/launch.log) | planner_server | past/INFO | 启动前 | 2.052000 | 2.222000 | 170.000 | base_link → map |
| [tf_restamp_02:355](tf_restamp_02/launch.log) | controller_server | future/ERROR | 任务中 | 43.128000 | 43.103000 | 25.000 | map → odom |
| [tf_default_03:339](tf_default_03/launch.log) | controller_server | future/ERROR | 任务中 | 24.228000 | 24.200000 | 28.000 | map → odom |
| [tf_default_03:381](tf_default_03/launch.log) | controller_server | future/ERROR | 任务中 | 56.664000 | 56.600000 | 64.000 | map → odom |
| [tf_restamp_03:259](tf_restamp_03/launch.log) | planner_server | past/INFO | 启动前 | 0.576000 | 2.222000 | 1646.000 | base_link → map |
| [tf_restamp_03:260](tf_restamp_03/launch.log) | planner_server | past/INFO | 启动前 | 1.080000 | 2.222000 | 1142.000 | base_link → map |
| [tf_restamp_03:262](tf_restamp_03/launch.log) | planner_server | past/INFO | 启动前 | 1.584000 | 2.222000 | 638.000 | base_link → map |
| [tf_restamp_03:263](tf_restamp_03/launch.log) | planner_server | past/INFO | 启动前 | 2.088000 | 2.222000 | 134.000 | base_link → map |
| [tf_restamp_03:349](tf_restamp_03/launch.log) | controller_server | future/ERROR | 任务中 | 41.868000 | 41.843000 | 25.000 | map → odom |
| [tf_restamp_03:393](tf_restamp_03/launch.log) | controller_server | future/ERROR | 任务中 | 74.088000 | 74.084000 | 4.000 | map → odom |
| [tf_restamp_03:437](tf_restamp_03/launch.log) | controller_server | future/ERROR | 任务中 | 106.344000 | 106.328000 | 16.000 | map → odom |
| [tf_default_diag_01:363](tf_default_diag_01/launch.log) | controller_server | future/ERROR | 任务中 | 48.060000 | 48.002000 | 58.000 | map → odom |
| [tf_default_diag_01:406](tf_default_diag_01/launch.log) | controller_server | future/ERROR | 任务中 | 80.424000 | 80.402000 | 22.000 | map → odom |
| [tf_restamp_diag_01:262](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | 启动前 | 1.008000 | 2.225000 | 1217.000 | base_link → map |
| [tf_restamp_diag_01:263](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | 启动前 | 1.512000 | 2.225000 | 713.000 | base_link → map |
| [tf_restamp_diag_01:264](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | 启动前 | 2.016000 | 2.225000 | 209.000 | base_link → map |

future 的差值为请求时间−最新 TF；past 为最早 TF−请求时间；age_detail 为 Data time−Transform time。这里的差值是查询所缺时间覆盖，不是独立测得的网络传输延迟。

其他 ERROR/FATAL 类型及行为失败 WARN（包括 Spin 碰撞预警、导航失败后续输出和关闭期进程错误）如下；完整逐行内容在 [analysis.json](analysis.json)。

| 节点与归一化消息 | default 正式 | restamp 正式 | 诊断合计 |
| --- | --- | --- | --- |
| async_slam_toolbox_node: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| behavior_server: Collision Ahead - Exiting Spin | 0 | 4 | 0 |
| behavior_server: [spin] [ActionServer] Aborting handle. | 0 | 4 | 0 |
| behavior_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| behavior_server: spin failed | 0 | 4 | 0 |
| bt_navigator: Goal failed | 6 | 6 | 2 |
| bt_navigator: [navigate_to_pose] [ActionServer] Aborting handle. | 6 | 6 | 2 |
| collision_monitor: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| controller_server: Failed to make progress | 1 | 1 | 6 |
| controller_server: [follow_path] [ActionServer] Aborting handle. | 8 | 7 | 8 |
| controller_server: process exit -2 (shutdown=True) | 1 | 0 | 0 |
| gz: process exit -11 (shutdown=True) | 3 | 3 | 2 |
| lifecycle_manager: process exit 255 (shutdown=True) | 1 | 0 | 0 |
| observation_markers: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| opennav_docking: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| planner_server: process exit -2 (shutdown=True) | 1 | 0 | 0 |
| robot_state_publisher: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| route_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| smoother_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| target_mapper: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| trace_recorder: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| velocity_smoother: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| waypoint_follower: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| wheel_odometry: process exit -2 (shutdown=True) | 0 | 1 | 0 |

| TF 消息过滤器信息 | default 正式 | restamp 正式 | 诊断合计 |
| --- | --- | --- | --- |
| planner_server:filter_before_cache | 10 | 11 | 4 |

过滤器 queue_full / before_cache 信息与显式 TF 外推异常分开统计，不能逐条等同为导航失败。

## 4. 两次独立诊断：各 TF 段的接收时间与时间戳之差

诊断脚本 [tf_receipt_probe.py](tools/tf_receipt_probe.py) 只被动订阅动态 `/tf`（以及 ROS 仿真时钟 `/clock`）；不查询 TF、不发布控制、不读取真值。接收时间取探针回调内 ROS 仿真时间，逐条保留原始值。为排除启动/关闭阶段，下表使用 C 任务 start_sim_time 至 end_sim_time 的窗口，完整启动期统计另存 analysis.json。

定义：**有符号时间戳年龄 = 收到时的仿真时间 − TF 时间戳**。负值表示该 TF 带未来时间戳，不能解释成负网络延迟或更高定位精度；探针自身调度也影响该测量。

| 运行 | TF 段 | 样本 | 平均 ms | 最大 ms | 最小 ms | 中位数 ms | P95 ms | 正年龄样本 | 未来戳样本 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 5711 | -83.691 | 31.000 | -197.000 | -83.000 | 10.000 | 473 | 5238 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 3367 | 0.003 | 9.000 | 0.000 | 0.000 | 0.000 | 1 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 10020 | -1999.712 | -1997.000 | -2000.000 | -2000.000 | -1997.000 | 0 | 10020 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 5567 | 0.001 | 3.000 | 0.000 | 0.000 | 0.000 | 1 | 0 |

补充列出相邻 TF 接收回调的最大间隔，防止把“收到时的年龄很小”误解成发布/接收始终连续；单调墙钟仅作探针诊断，不参与任务预算。

| 诊断运行 | TF 段 | 最大仿真接收间隔 ms | 最大墙钟接收间隔 ms |
| --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 3441.000 | 3442.102 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 45.000 | 45.934 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 21.000 | 24.064 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 39.000 | 41.725 |

| 诊断运行 | TF 段 | 最长间隔前/后接收时刻 s | 前一消息时间戳 s | 下一消息时间戳 s |
| --- | --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 116.751 / 120.192 | 116.801 | 120.200 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 81.612 / 81.657 | 81.612 | 81.648 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 128.010 / 128.031 | 130.010 | 130.031 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 190.476 / 190.515 | 190.476 | 190.512 |

两个原始采样文件为 `tf_default_diag_01_tf_receipts.jsonl` 与 `tf_restamp_diag_01_tf_receipts.jsonl`。诊断运行增加订阅/回调负载，未混入六次正式运行的汇总。

## 5. B 记录器与定位误差

| 运行 | 记录器状态 | 位姿行数 | 全程地图位姿无效 | 任务窗口无效/总行 | 任务窗口无效率 % | 结构异常行 | 记录器 TF 日志条数 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | closed | 3584 | 160 | 154/3483 | 4.421 | 0 | 0 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | closed | 3291 | 65 | 6/3133 | 0.192 | 0 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | closed | 3206 | 230 | 222/3116 | 7.125 | 0 | 0 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | closed | 3516 | 70 | 11/3356 | 0.328 | 0 | 0 |
| [tf_default_03](tf_default_03/experiment_check.json) | closed | 3470 | 172 | 164/3383 | 4.848 | 0 | 0 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | closed | 3225 | 70 | 11/3067 | 0.359 | 0 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | closed | 3454 | 167 | 157/3367 | 4.663 | 0 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | closed | 5730 | 59 | 0/5567 | 0.000 | 0 | 0 |

“结构正常”只表示 CSV 可解析、必需数值有限，map_valid=false 时地图坐标为空是 B 的设计；不表示每行均有有效地图位姿。B 的 trace_recorder.lookup 会捕获 TransformException 并返回 None，**不打印该异常**，因此日志零条不能证明零 TF 查询失败。应结合 invalid_reason、元数据计数与任务窗口有效率判断。

| 运行 | 全部无效原因及数量 |
| --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 159, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 65} |
| [tf_default_02](tf_default_02/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 229, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 70} |
| [tf_default_03](tf_default_03/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 171, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 70} |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 166, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 58, 'recorder_stopped_before_tf': 1} |

| 运行 | 任务启动前无效/总行 | 任务结束后无效/总行 |
| --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | 5/78 | 1/23 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | 59/142 | 0/16 |
| [tf_default_02](tf_default_02/experiment_check.json) | 7/74 | 1/16 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | 59/142 | 0/18 |
| [tf_default_03](tf_default_03/experiment_check.json) | 7/74 | 1/13 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | 59/142 | 0/16 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | 9/75 | 1/12 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | 58/141 | 1/22 |

定位误差：**未测量**。现有离线定位评估需要独立真值轨迹，本次没有采集运行时真值；不能用 B 的 odom/map 轨迹自比替代独立误差。有效记录率只能部分说明轨迹是否可用于评估，不能证明 restamp 不影响轨迹精度。

## 6. 失败、无效运行与保留情况

| 运行 | 实验有效性 | 失败/终止说明 |
| --- | --- | --- |
| [tf_default_02](tf_default_02/experiment_check.json) | 有效；纳入对应统计 | recovery_limit; 已验证停稳 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | 有效；纳入对应统计 | recovery_limit; 已验证停稳 |

参数错误或启动无效才使用新 ID 补跑；条件相关的 TF/恢复失败不丢弃、不通过补跑替换。所有日志、地图、参数读回及失败结果均保留，未覆盖已有运行目录。关闭期若 Gazebo 报 -11，会在其他错误表中列出；应与任务运行中的故障分开看。

| 运行 | 进入恢复/达到上限的原因 | Spin 终态与次数 |
| --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | {'sensor_or_tf_stale': 2} | {'status=4,error=0,cancel_requested=False': 5, 'status=5,error=0,cancel_requested=True': 1} |
| [tf_default_02](tf_default_02/experiment_check.json) | {'sensor_or_tf_stale': 3, 'recovery_limit': 1} | {'status=4,error=0,cancel_requested=False': 4} |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | {'sweep_timeout': 3, 'recovery_limit': 1} | {'status=4,error=0,cancel_requested=False': 2, 'status=6,error=703,cancel_requested=False': 4} |
| [tf_default_03](tf_default_03/experiment_check.json) | {'sensor_or_tf_stale': 3} | {'status=4,error=0,cancel_requested=False': 4} |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | {'sensor_or_tf_stale': 2} | {'status=4,error=0,cancel_requested=False': 5} |

Spin 的失败没有专用核心事件，按原有超时进入恢复；因此 recovery_limit 不能自动归因于 TF，也不能只看 NavigateToPose 的 102 数量评判整体运行。

## 7. 结论、推测与局限性

**数据直接显示：本次没有观察到 102 导航中止减少。** 六次正式运行中，default 发出 20 个导航目标，13 成功、6 个以 102 中止、1 个主动取消；restamp 发出 17 个，11 成功、6 个以 102 中止、0 主动取消。排除主动取消后分别为 6/19（31.6%）和 6/17（35.3%）。每次 102 数量的中位数均为 2；这不是统计检验，也不能从诊断单次 restamp 的 7/7 成功推翻正式运行结果。

**两种失败机制需要分开。** default 正式运行共触发 9 次 `tf:stale_or_future` 健康事件，第二次因此达到恢复上限；restamp 正式运行没有该健康事件，但第二次连续四次 Spin 以 703 中止，日志为 `Collision Ahead - Exiting Spin`，随后按既有核心超时逻辑达到恢复上限。这是保留的行为失败，未改安全距离、扫描或恢复参数来规避。两组均有 2/3 次按预期探索耗尽；八次运行的最后停稳均经 B 轮式里程计交叉核对。耗时和距离包含提前失败的运行，不能把较短时间或较少行程解释成效率提高。

**独立诊断将线索指向 map→odom 的可用性，但没有确定内部根因。** default 诊断中，该段在仿真 116.751–120.192 s 没有新的接收样本，间隔 3.441 s（墙钟约 3.442 s）；前一 TF 时间戳为 116.801 s。该空档覆盖 C 在 119.001 s 的 TF 健康告警。同期 odom→base_footprint 全任务最大接收间隔仅 45 ms，收到时的最大时间戳年龄 9 ms。因此，本次观测不支持把这个秒级空档归给 B 轮式里程计 TF，应优先检查 map→odom 发布/传输链路。

restamp 诊断中 map→odom 最大接收间隔为 21 ms，odom→base_footprint 为 39 ms；但 map→odom 的时间戳平均领先收到时刻约 1999.712 ms，是未来时间戳，不能解释为网络或计算延迟降低了两秒。该次未复现长空档；仅各一次诊断，无法区分 SLAM 内部计算/锁等待、线程调度、发布过程与传输路径，也不能说明正式运行中的所有 102 均由同一机制引起。正式运行的 12 条 controller_server future 异常均是 map 与 odom 间的查询，时间覆盖缺口为 default 4–64 ms、restamp 4–25 ms；restamp 另有 12 条 planner_server past 日志，全部发生在任务启动前。

**对 B 轨迹评估的影响并非“完全没有”。** 八次 `poses.csv` 都可解析、必需数值有限、记录器最终为 `closed`。正式任务窗口中地图位姿无效率的中位数为 default 4.848%、restamp 0.328%；但 restamp 任务启动前每次均有 59 行无效地图位姿，default 为 5–7 行。此次 restamp 的任务段记录可用性较好，同时存在更大的启动缺口；不能据此判断位置更准或时间对应无偏。记录器静默捕获 TF 查询异常，因此其日志没有 TF 查询报错并不代表没有无效位姿。独立定位误差**未测量**。

本次没有参数错配、启动失败或探针失败，八次均是有效实验观测，无无效运行补跑。保留两次正式任务失败以及全部关闭期进程日志。八次 Gazebo 均在试验结束、收到 SIGINT 后以 -11 退出；另有部分节点在关闭期出现 -2 或 255。它们发生在 C 已保存结果并验证停稳之后，B 元数据最终均闭合，故作为关闭阶段问题单列，没有把它们误算为导航/TF 运行失败，也没有用新运行替换既有测量。

共同限制：仅分支地图、每组 3 次；随机种子未受控；两项参数同时改变，无法分离各自作用；自主路线随失败而变化；诊断各只有一次且有观测负载；接收时间戳年龄不等于计算/网络延迟；未测独立定位误差。与旧仿真自带里程计的 18/18 结果不作直接归因比较。

## 8. 可转发给 B 的中文小结（不超过 8 行）

```text
我用同一 B 轮式里程计栈，只改 restamp_tf 和 transform_timeout，交替完成每组 3 次正式运行。
102 中止为 default 6/19、restamp 6/17（分母排除主动取消），本次没有观察到减少。
default 有 9 次 TF 健康告警；restamp 没有，但一次因 Spin 703 碰撞预警达到恢复上限。
独立诊断中 default 的 map→odom 最大接收间隔为 3.441 s，odom→base 为 45 ms；restamp 分别为 21/39 ms。
restamp 的 map→odom 时间戳约领先 2 s；这不是定位精度或真实处理延迟改善的证明。
B 记录器任务段地图位姿无效率中位数为 4.848%/0.328%，但 restamp 启动缺失更多；定位误差未测量。
八次均验证停稳；样本少、种子不受控，诊断线索偏向 map→odom 可用性，尚未确认内部根因。
```

复核入口：[原始分析](analysis.json)、[每次指标 CSV](run_metrics.csv)、[版本和参数证据](provenance.json)、[最后完整性核对](final_integrity.json)。本次未修改 B/A、任务逻辑、mission 默认参数或工作日志；未提交、推送或联系队友。
