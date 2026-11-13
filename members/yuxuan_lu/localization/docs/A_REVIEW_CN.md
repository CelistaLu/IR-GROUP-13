# A 的地图与仿真提交审查

审查日期：2026-11-13。来源：`IR-GROUP-13-features-A_simulation.zip`。
审查范围是这一份分支快照，不能由此判断其他组员或其他分支的最新进度。

**结论：方向符合老师要求，适合作为第一张 MVP 联调地图；尚不能算整个最终项目已经达标。**
老师要求的是“自主探索服务于明确的巡检任务”，而不仅是建图。A 已经把任务目标实体放进场景，这一步是有效进展。

## 实际发现

| 项目 | 文件证据 | 判断 |
|---|---|---|
| 地下分叉场景 | `config/underground_branch*.sdf.xacro`，26 段墙 | 有主通道、分叉、房间、死路；没有环路 |
| 任务目标 | `underground_branch_signs.sdf.xacro` + 三个 `.dae` | ELECTRIC、VALVE、EXIT 三块真实可渲染图案，48×32 cm |
| 机器人传感器 | `tb3_rgb.sdf.xacro` | 差速 TB3、2D LiDAR、320×240 RGB / 5 Hz |
| 在线 SLAM 启动意图 | `scripts/start_branch_signs.sh` 中 `slam:=True` | 并非只提供“已知地图+AMCL”方案；但启动配置不等于已验收 |
| 导航记录 | `docs/navigation_*.txt` | 有成功目标记录，但未提供足够信息把它们归属于当前带标牌世界 |
| 已保存地图 | `maps/underground_branch_v1.pgm/.yaml` | 有实际栅格图；不是完整运行或任务完成证明 |
| 感知、自动探索、巡检状态机 | `src/` 只有 `.gitkeep` | 此快照尚未包含这些算法 |
| 其他两种布局 | 当前 ZIP | 未发现独立环路地图、独立阻塞变体及其测试 |

## 地图几何检查

![从 SDF 重建的平面图](map_review.png)

使用 2.5 cm 栅格和 0.22 m 圆形净空近似检查：起点连通区域没有通过墙缝漏到外部；三个标牌前均存在从起点可达、二维视线无遮挡的采样观察位置。
这是静态近似，不包含完整机器人扫掠外形、标牌板体碰撞、相机上下视角、渲染和真实导航。
不能由此保证 Nav2 每次成功或 CV 检出率。详细数据见 `map_static_checks.json`，可用 `scripts/review_map.py` 重生成。

## 合并前要解决的事项

### P1：当前标牌与原 ArUco 设想不同

这三块是彩色图案和文字，不是 ArUco，也没有编码数字 ID。
这**不违反老师要求**，老师允许简单可靠的感知；但不能把现有图案直接送给 ArUco 检测器。
建议先保留 A 的图案：颜色候选 + 四边形检测 + 图案/类别确认，用已知宽高和 CameraInfo 做 PnP。
若 A 选择更稳妥的 ArUco，需要另改图案资源和 proposal 描述；B 的位姿转换无需重写。
本次 B 接口使用 `sign_electric/sign_valve/sign_exit`。当前每类只一块，类别可映射到唯一实例；以后同类多块时必须重新解决实例识别，不能全部去重成一块。

### P1：相机几何和 ROS TF 必须统一

原 SDF 的 camera_link pose 为 `(0.069,-0.047,0.107)`，sensor 又偏移 `(0.064,-0.047,0.107)`。
零旋转下这会叠加为约 `(0.133,-0.094,0.214)`，不是任意一行单独写的相机位置。
camera_joint 还写了另一组 pose；SDF joint pose 不能按 URDF joint origin 理解。
默认 TB3 robot_state_publisher 的 URDF 也不是这份自定义 RGB SDF。

B 的新 launch 只修改临时副本：相机统一为 base_link 下 `(0.064,-0.047,0.107)`，sensor 本地 pose 置零；配套发布一致的 optical TF、Image 和 CameraInfo。
这属于明确的集成配置变化，A 需要检查新的相机画面和标牌可见性。A 原文件未改。

### P1：自编 odometry 不能与 Gazebo odometry 重复发布

原 DiffDrive 输出 `/odom` 和 `/tf`。本次自编轮式里程计也需要这两个接口，因此必须明确唯一发布者。
B 临时机器人副本把内置输出移到 `/sim_internal/*` 且不桥接；轮子驱动保持不变。
运行时只用测得的 JointState.position，绝不从 cmd_vel 推算假测量，不读 world 真值。
轮半径 0.033 m、轮距 0.287 m 跟随 A 的 DiffDrive 参数；几何左右 y=±0.144 m 对应 0.288 m，轻微差异需 pilot 检查后统一校准。

### P1：探索结束与巡检完成不同

场景跨度约 7 m，LiDAR max range=20 m；主通道两个目标可能很早暴露，但相机不一定看清。
按 320 像素宽、约 60° 水平视角估算，5 m 处 0.48 m 宽标牌只有约 27 像素宽，文字更小。
当前标牌主要放在主通道两端及北侧房间；南侧房间和右上支路没有目标。

C 应在已建图区域保留未完成的 inspection viewpoints/重访候选，或为新发现目标安排有界观察。
如果暂不实现重访，`frontier_exhausted` 且缺目标必须记录为未完成，不能算成功。
需要 A 实测可靠识别距离，再与 C 确定相机扫描/靠近策略。不是单纯把 LiDAR 量程随意调小就能证明策略有效。

### P2：实验场景还不完整

这张分叉图可直接用于当前 MVP。按之前三布局方案，还应补：环路布局、封堵/死路布局。
固定每张图的目标位置/方向，再给 Baseline 和 Proposed 完全相同的环境、起点、随机种子、时间预算和感知代码。
否则看不出“目标重新评估”本身是否改善了巡检效果。

### P2：真值和证据边界

`config/underground_branch_signs.json` 包含 world 真值坐标，只供场景生成和离线评价。
不能交给运行时搜索/目标定位模块作为答案。现存 PGM 也不作为未知环境探索的先验。
map、odom、world 不是天然相同坐标系。起点 world=(-2,0) 不代表 map 中也必须是(-2,0)。
位置误差评价必须预先确定独立 map→world 对齐，不能用待评价的三个目标拟合后再宣称很准。

### P3：文档清理

README 和旧 UTM 说明仍称项目世界/SLAM 是 future work，与新增文件存在不同步；更新实际已测项即可。
`add_inspection_signs.py` 顶部 imports/chdir/assets 初始化重复；不妨碍地图本身，但应清理。
建议每次测试记录：代码版本、启动命令、地图、传感器、目标、结果、截图/rosbag 与失败原因。

## 给组内的判断

不用推翻 A 的地图。先把它作为 branch-layout 的第一张测试世界，完成“识别一块标牌→定位到地图→确认记录”的闭环。
之后再增加其他布局、目标重评估策略和 paired experiments。
完整达标还需要 A 的视觉输出、B 的真实环境验收、C 的任务逻辑，以及 D 的可复现实验和独立评分。
