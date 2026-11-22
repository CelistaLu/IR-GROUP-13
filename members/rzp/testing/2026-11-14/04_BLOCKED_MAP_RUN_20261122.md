# 后续集成测试运行记录：rzp_blocked_01

- 日期：2026-11-22
- 环境：VMware 中 Ubuntu 24.04 + ROS 2 Jazzy
- 工作目录：`~/G13_ThreeMaps/members/yuxuan_lu/localization`
- 测试版本：`f688e69248e4e1028f13c06395b59ae8b329467d`
- 启动命令：`bash scripts/start_with_a.sh scenario:=blocked navigation:=true record:=true run_id:=rzp_blocked_01`
- 证据目录：[evidence/rzp_blocked_01/](evidence/rzp_blocked_01/)

本轮补测第三张地图 `blocked` 的启动、传感器、短距离导航和停车。

## 环境确认

两个 ROS 包编译成功，Nav2 和 SLAM 已激活。探针收到地图、激光扫描和 320 × 240 的相机数据。首次检查显示 `/odom` 发布者为 0，复查确认只有 `wheel_odometry` 一个发布者并收到位姿消息。两项 TF 查询均在发现阶段后输出有效变换。

## 测试与结果

1. **短距离导航通过。** 探针从当前地图的已知空闲区选出约 (0, 0.8) 的目标。Nav2 返回成功，里程计测得起止位移 0.844 m。
2. **到达后停车通过。** 新鲜里程计数据在连续 2 秒仿真时间内满足线速度低于 0.02 m/s、角速度低于 0.05 rad/s。自发送目标到停车检查完成共 26.523 秒仿真时间。
3. **位姿与建图记录。** 9,479 条位姿中，9,454 条取得同时间戳的地图变换（99.74%）。其余 25 条记录了 TF 不可用。已知栅格面积从 3.7825 m² 增至 19.3325 m²。
4. **记录器关闭待查。** 导出的 CSV 可读，但退出并复制后，原始 `metadata.json` 仍显示 `recording`。关闭时的日志尚不足以确定原因。

## 保存的证据

- [probe.json](evidence/rzp_blocked_01/probe.json)：目标、位移、传感器样本数和探针结果。
- `camera_before.ppm`、`camera_after.ppm`、`map.pgm`：导航前后相机帧与地图快照。
- `poses.csv`、`map_area.csv`、`mapped_observations.csv`、`metadata.json`：原始记录。
- `rzp_blocked_01_runtime.log`、`rzp_blocked_01_odom.log`：启动检查与里程计复查。

## 范围与限制

位移和停车速度来自里程计，未与独立真值对齐。已知栅格面积用于描述建图记录。本轮标牌观测表只有表头，完整绕行、标牌去重、自主探索失败后自动重新选点、任务超时与整轮巡检仍待集成验证。

## 下一轮建议

接入检测、定位与任务规划后，记录同一块牌在多帧及重访时的确认 ID 和最终计数。自主探索测试应保留失败结果、自动发出的新目标和后续实际移动。在下一轮退出时同时保存启动终端的关闭日志，用于定位元数据没有写入结束状态的原因。

