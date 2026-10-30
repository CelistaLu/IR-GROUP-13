# 四人开工指南

本仓库是与你们最终 proposal 对齐的开发框架，目前没有完成机器人算法或仿真任务。
先跑 README 中的检查命令，再按各自目录开发。ROS 部分在 Ubuntu 24.04 VM 中进行。

| 人员 | 从哪里开始 | 第一次要展示什么 |
|---|---|---|
| A Sheng Lin | g13_perception/sign_detector.py | 图片中识别一个标牌，输出 ID、相对位姿和时间；之后接相机及 Nav2 |
| B Yuxuan Lu | g13_localization/wheel_odometry.py、target_mapper.py | 轮反馈更新位姿和 TF；有效观测变换到地图坐标 |
| C Yutian Wu | g13_exploration/mission_controller.py | 模拟消息触发确认、去重、超时和结束，之后接真实检测 |
| D Zhengpeng Ren | g13_bringup、g13_evaluation | 小世界、传感器、启动和运行记录；组织集成测试 |

代码入口目前会明确报告 NOT IMPLEMENTED，不能把它当作已完成的算法。
消息定义位于 g13_interfaces，四人先一起核对 INTERFACES.md 再改接口。

第一次集成目标：一个标牌、小地图、Baseline，自主找到 → 确认 → 估计地图位置记录 → 停车。
先完成这个闭环，再做三个目标、三类地图和 Proposed，不同时开工全部可选功能。

停止条件由 C 实现，A 协助取消导航和控制交接，B 核对时间与速度，D 组织测试。
每个人自测和修复自己模块；另一人复核。正式实验四人分担，不全压给 D。
任务计时统一用仿真时间；两种方法用相同预算。停车响应只是系统检查。

参数模板的 null 表示还没确定：不要随便填一个数就作为正式实验标准。
36 次清单是计划，不是假造实验结果；只有真实运行、有日志证据才能统计。

每次完成任务，把代码、测试命令、截图／日志、遇到的问题写进自己的 PR。
当前还没有配置 GitHub 成员邀请与强制审查；用户名和权限需要在目标仓库中落实。
