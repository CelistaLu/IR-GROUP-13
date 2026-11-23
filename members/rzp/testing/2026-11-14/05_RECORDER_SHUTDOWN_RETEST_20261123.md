# 后续集成测试运行记录：rzp_shutdown_20261123_222749

- 日期：2026-11-23
- 环境：VMware Ubuntu，ROS 2 Jazzy
- 场景：blocked，开启导航和记录
- 证据目录：[evidence/rzp_shutdown_20261123_222749/](evidence/rzp_shutdown_20261123_222749/)

## 测试与结果

启动仿真后未发送导航目标，通过 Ctrl+C 停止。退出后在 Ubuntu 原目录查看 metadata.json，再复制原始文件。记录器关闭检查通过。

- 状态为 closed，停止原因为 recorder_shutdown。
- 仿真开始和结束时间分别为 0.021 s 和 90.237 s。
- 记录了 2,494 条有效地图位姿、10 条无效地图位姿和 90 条地图记录。

## 保存的证据

- [原始元数据](evidence/rzp_shutdown_20261123_222749/rzp_shutdown_20261123_222749_metadata.json)
- [启动日志](evidence/rzp_shutdown_20261123_222749/rzp_shutdown_20261123_222749_launch.log)

## 范围与限制

启动日志确认 Nav2 已激活，导出的日志没有完整退出过程。关闭结果依据元数据。上次 run rzp_blocked_01 的 recording 状态保留，根因仍未确定。两次运行的机器人模型哈希不同，不能据此判断上次问题已修复。
