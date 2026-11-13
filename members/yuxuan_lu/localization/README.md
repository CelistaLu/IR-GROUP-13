# B — Yuxuan Lu: localisation and target mapping

**2026-11-13 · 基于 A 的 features-A_simulation ZIP；未读取其他分支。**

这是可编译结构、算法实现和联调配置，不是已经通过 Gazebo 验收的成品。
本次环境没有 ROS 2/Gazebo：离线测试已执行，ROS smoke、colcon 和仿真测试尚未执行。
A 的文件逐字保留；新增内容均位于 `members/yuxuan_lu/localization/`。

先读 [地图审查](docs/A_REVIEW_CN.md)，再按本文件运行；接口见 [INTERFACES.md](docs/INTERFACES.md)。

## 你这部分现在实现了什么

| 模块 | 输入 → 输出 | 你的具体工作 |
|---|---|---|
| `core.py` / `wheel_odometry.py` | 实测 `/joint_states` → `/odom` + `odom → base_footprint` | 差速轮式里程计、直线/转弯积分、速度及近似协方差、时间戳/跳变检查 |
| `integration.py` / launch | A 的世界及机器人 → B 联调环境 | 隔离 Gazebo 自带 odom/TF，配置传感器桥接和一致的相机光学坐标系 |
| `slam.yaml` | `/scan` + 自编 odom → `/map` + `map → odom` | 配置使用已有 slam_toolbox；没有声称自行实现 SLAM |
| `target_mapper.py` | A 的相机相对标牌位姿 → 地图坐标观测 | 严格使用图像采集时刻 TF，有限等待、过期和无效观测拒绝 |
| `trace_recorder.py` | odom/map → CSV | 记录运动估计及已知地图面积，不把面积冒充真实覆盖率 |
| `evaluation.py` | C 的最终记录 + 离线真值 + 独立坐标对齐 → 误差 | 统计目标位置误差、类别正确性、漏检；不代替完整任务评分 |

**A 仍需提供图像检测和相机相对位姿；C 负责探索、确认、去重和停止；D 负责实验组织与汇总。**
不能把 B 的 `/inspection/mapped_observations` 直接当成已完成巡检。

## 第一次在 Ubuntu 24.04 / ROS 2 Jazzy 上运行

解压完整交付包，保持 `members/sheng_lin/` 与 `members/yuxuan_lu/` 的相对路径。
在仓库根目录打开终端：

```bash
cd members/yuxuan_lu/localization
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --base-paths src
source install/setup.bash
bash scripts/test_offline.sh
```

如果本机尚未安装 rosdep/colcon，应先按课程环境安装；不要在 macOS 系统 Python 中运行 ROS 节点。
本包声明了 ROS 运行依赖。离线测试另需 Python `numpy` 和 `PyYAML`；地图审查图重生成另需 `scipy matplotlib Pillow`。
第一次编译失败请保留完整错误，不要通过删除依赖或替换算法绕过。

### 1. 先做 ROS 消息/TF smoke 测试（无 Gazebo）

```bash
ROS_DOMAIN_ID=113 python3 scripts/ros_smoke.py
```

使用一个没有其他机器人节点的 Domain。这里的消息全部是合成测试输入，不是实验结果。
测试轮角顺序、ROS 发布和历史 TF；尚未在本次开发环境执行。

### 2. 启动 A 地图 + B 里程计 + 在线 SLAM

```bash
bash scripts/start_with_a.sh
```

默认 `navigation:=false`，便于先检查 odom、相机和 TF，不会自动探索。
**不要同时运行 A 的 `start_branch_signs.sh` / `start_branch.sh`，也不要启动第二个机器人状态发布器。**
这一套 launch 自己启动 Gazebo、桥接、robot_state_publisher、轮式里程计、SLAM 和 target_mapper。
机器人起点保持 A 的 world `(-2, 0, yaw=0)`，odom 从 `(0,0,0)` 起算。

另一终端（同目录）运行：

```bash
bash scripts/runtime_check.sh
```

验收要求：

- `/joint_states` 有 `wheel_left_joint`、`wheel_right_joint` 和有效 position/stamp。
- `/odom` 只有 `wheel_odometry` 一个发布者。
- `/diagnostics` 中 `g13/wheel_odometry` 为 OK；静止时速度接近零。
- TF 链是 `map → odom → base_footprint → base_link → inspection_camera_link → inspection_camera_optical_frame`。
- SLAM 为 active，`/map` 逐步产生；不加载现有 PGM 作为运行先验。
- Image 与 CameraInfo 的 frame_id 均为 `inspection_camera_optical_frame`，内参有效、时间同源。
- 用 RViz Image 显示检查真实画面、正面图案、朝向和遮挡，不能只看话题存在。

`tf2_echo` 持续输出时 timeout 属预期；其余 CHECK FAILED 必须排查。

### 3. 再启用导航测试

完全停止上一次启动后：

```bash
bash scripts/start_with_a.sh navigation:=true record:=true run_id:=b_pilot_001
```

在 RViz 先发送一个短距离、清晰可达的目标。确认成功/取消/停止，再测试转弯和房间。
这是手动导航联调，不是自主探索；自动 Frontier 策略由 C 接入。
新一轮用新 run_id；已有结果目录拒绝覆盖。
参数中的阈值是 pilot 起始值，并非已校准的最终实验标准。冻结参数后才能做 paired runs。

### 4. A 接上检测，B 输出地图观测

A 发布 `g13_interfaces/msg/SignDetection` 到 `/inspection/detections`。
现有标牌不是 ArUco，接口采用字符串 ID；具体必填字段见 INTERFACES。
`target_mapper` 使用**该图像时刻**的 `map ← camera_optical` 变换；查不到时输出 `valid=false`。
不要为了“跑通”填入 SDF 真值位置或最新 TF。

### 5. 提交到现有仓库

只复制新增的 `members/yuxuan_lu/` 到你的最新本地仓库，不要用整包覆盖同学后续提交。
若仓库已有 `g13_interfaces` 或 `g13_localization` 同名包，要合并代码和消息定义，不可让 colcon 同时发现两个同名包。
本包的消息是 v0.2，不能与早期 numeric marker_id 的模板混用。
建议在当前团队分支基础上建立 `features/B_localization`，完成本机验收后提交 PR。
此次未向 GitHub 推送。

## 你需要能解释的算法

轮角增量乘轮半径得到左右行程：`dl = r Δφ_left`、`dr = r Δφ_right`。
平均行程 `ds=(dl+dr)/2`，航向增量 `dθ=(dr-dl)/wheel_separation`。
本实现按一小段恒曲率圆弧积分；直线是 `dθ → 0` 的稳定极限。
轮反馈误差会累积，所以 SLAM 用激光扫描匹配修正 map→odom；不能声称轮式 odometry 消除了漂移。
协方差采用可调的轮行程噪声近似，参数需通过真实仿真轨迹检查，不是校准完成的置信区间。

坐标转换是 `T_map_target(t_image) = T_map_camera(t_image) · T_camera_target(t_image)`。
PnP 的 tvec 是标牌相对相机位置，既不是机器人位置，也不是 world 真值。
地图回环可能改变后续 map 坐标；本版保留图像时间与原观测供日志重处理，不实现全局语义地图优化。

更多验收与分工：[ACCEPTANCE_CN.md](docs/ACCEPTANCE_CN.md)。
来源与 AI 使用记录：[REFERENCES_AND_AI.md](docs/REFERENCES_AND_AI.md)。
