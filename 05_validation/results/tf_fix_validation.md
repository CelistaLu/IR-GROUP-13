# TF 修复与 Baseline 完整探索复测

日期：2026-11-14。范围：修复 TF 时间覆盖问题，重跑第一张分支地图的 Baseline，并独立评估地图覆盖。没有加入目标检测、独立任务状态机或 Proposed 策略。

## 问题与修改

此前 Nav2 报 map→odom 的 future extrapolation，目标以 error_code=102 中止。本机5 Hz激光每0.2秒更新一次，SLAM默认用扫描时间加0.2秒发布TF，余量不足。

先启用 restamp_tf=true，但保留0.2秒余量，仍出现6次导航失败；189个诊断样本中最新 odom→base 时间戳最多比 map→odom 超前1.474秒。此记录只能证明时间覆盖有缺口，不能单凭它断定所有延迟来自哪一个调度或传输环节。

最终使用本机专用配置：restamp_tf=true、transform_timeout=2.0、transform_publish_period=0.02；关键节点 use_sim_time=true。保留原Nav2参数，不改探索评分、Frontier过滤或控制器插件。该设置维持最近 map→odom 估计的时间有效性，不预测未来机器人位置；需要同时检查精度与传感器健康。

官方实现依据：[slam_toolbox 2.8.5](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp)、[Nav2 MPPI路径转换](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/path_handler.cpp)。

配置位于 ../../04_config/frontier_nav_tf.yaml，运行前通过节点服务确认实际生效。start_test_scene.sh 与 start_branch_wsl.sh 均已接入；旧的正在运行场景不会自动更新。另修复 Ctrl+C 时先取消导航/保存再关闭 ROS 的顺序，避免重复 shutdown 报错。

## 最终复测

- 独立 ROS 域92、Gazebo分区 ir_tf_margin2；原域88场景未停止或重配。
- 测试预算600秒，实际约264.98秒自行结束，未耗尽预算。
- 18个导航目标全部成功；0失败、0取消、0活动目标重叠；日志中 TF transformPose 错误计数为0。
- 停止原因：frontiers_exhausted_under_filter。3个不同地图回调复查均为：原始Frontier 24格，安全Frontier 0格，有效聚类0个。
- 里程计行驶42.88 m，独立Gazebo真值轨迹约42.83 m。
- 结束后 /odom 单次读数的线速度和角速度所有分量均为0。
- 262个匹配位姿样本：位置RMSE 0.02729 m，最大误差0.07962 m。已观测墙体距离误差95分位0.04537 m。
- 262个TF诊断样本中，map→odom时间戳均覆盖最新odom时间；最小余量约0.434秒。此为采样诊断，不是对每次控制器查询的形式证明。

相较前一轮3分钟内4次TF失败，本轮没有再复现该故障；这是一次场景复测证据，不代表任意负载、地图或机器上均不会发生TF故障。2秒参数是本机配置，后续正式实验前仍需统一并冻结。

## 是否探索完整张地图

按场景墙体几何以0.05 m分辨率离线栅格化，以出生点所在的封闭连通自由区域为分母：

| 范围 | 总面积 | 已知覆盖率 |
| --- | --- | --- |
| 全部室内自由区域 | 20.5425 m² | 99.81745% |
| 距墙至少0.23 m且与出生点连通的机器人中心可达区域 | 13.8675 m² | 100% |

全部室内区域仍有0.0375 m²（15个评估栅格）未知，位于靠墙处。结论是“可达区域完整覆盖、室内几何区域基本完整”，不是“每个地图格都已观测”。无安全Frontier不等于严格的100%全图覆盖。

覆盖率评估用真值进行固定出生对齐 world_x=map_x-2、world_y=map_y，无拟合；真值不进入导航决策。地图分辨率、栅格对齐和定位误差会影响最后几个边界格。已知面积21.405 m²含占据格，不能作为室内自由面积的覆盖分母。

## 验证与留档

全部10项 Frontier/覆盖率测试通过，两个启动脚本语法检查通过。保留首次未成功修复的日志与参数；没有覆盖上轮成果。

- [最终运行事件与轨迹](frontier_tf_margin2/run.json)
- [最终精度指标](frontier_tf_margin2/evaluation.json)
- [覆盖率与残余区域坐标](frontier_tf_margin2/final_coverage.json)
- [覆盖图](frontier_tf_margin2/final_coverage.png)
- [轨迹与地图对照图](frontier_tf_margin2/validation.png)
- [实际参数](frontier_tf_margin2/parameters.json)
- [首次修复失败证据](frontier_tf_fixed/evaluation.json)

测试完成后关闭本轮隔离仿真。后续建议在多起点/布局复测，再决定是否处理贴墙残余格；本轮不继续扩展算法。
