# B 联调验收与下一步

## 当前验证状态

离线数学、拒绝逻辑、源文件结构和生成配置检查已通过；详见 `test_results.txt`。
未执行：colcon build、ROS smoke、Gazebo 渲染/导航、A 的真实视觉输入、整机任务和 paired runs。
因此交付状态是“B 实现与测试包，等待 Ubuntu 集成验收”，不能在报告里写“完整系统已经跑通”。

## 按这个顺序做

| 步骤 | 责任人 | 完成证据 |
|---|---|---|
| 1. 编译并运行离线与 ROS smoke | B | colcon 成功输出，两个 ROS smoke 用例通过 |
| 2. 启动世界和传感器 | A+B | Image 实际画面，CameraInfo 内参，scan，JointState |
| 3. 检查 TF 唯一性与相机外参 | B，A 复核 | /odom 仅一发布者；TF 树及一处已知几何点投影测试 |
| 4. 验证里程计 | B | 直行、原地转向、圆弧、静止、至少一个噪声/轮滑条件的独立真值误差图 |
| 5. SLAM 与导航 | B+A | map 连续生成、短目标到达/取消、无重复 TF |
| 6. 一块真实视觉标牌闭环 | A+B+C | 图像、ID、相机位姿、同一图像时间的地图位姿、C 的确认记录 |
| 7. 缺消息、缺 TF、超时 | B+C | invalid/ERROR、取消移动、恢复/退出与实际停止日志 |
| 8. 三目标巡检与两策略 | C 牵头，A+B 支持 | 不把 frontier_exhausted 当 success；一份完整事件和目标日志 |
| 9. 三布局 paired runs | D 组织，全员运行 | 固定起点/种子/参数/预算，同条件对比，保留失败 |

B 的离线测试中的“圆弧/圆周”是解析输入，不代替第 4 步真实仿真测试。
当前没有自动注入轮噪声的运行节点；噪声/轮滑条件需要由 D 的仿真配置固定后 B 验证。

## B 的范围边界

你需要掌握轮式 odometry 计算、TF 链、SLAM 的作用、图像时间戳以及 camera→map 转换。
你不用代替 A 写 CV 检测器，也不用替 C 写探索和停止状态机。
测试不是全交给 D：每个模块负责人测自己的模块，D 组织整机实验和统计。

## 位置误差评估示例

安装/构建后，在 localization 目录：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/evaluate_targets.py \
  --records /path/to/confirmed_targets.csv \
  --truth ../../sheng_lin/simulation/config/underground_branch_signs.json \
  --alignment /path/to/independently_fixed_alignment.json \
  --tolerance 0.25 \
  --output /path/to/new_target_score.json
```

`0.25` 只是调用示例，不是已经确定的评分标准。正式 tolerance 必须先按感知精度与任务需求冻结。
对齐 JSON 的含义为 world_from_map，例如 `{ "x": -2, "y": 0, "z": 0.01, "yaw": 0, "method": "..." }`。
这些数值只是格式例子：实际 map 初始朝向/位置、地面高度须独立验证；不要直接照抄。
world 中机器人生成高度 0.01 m，而二维 map 通常以机器人平面为 z=0；3D 标牌误差尤其不能漏掉高度基准。
算法读取的真值仅在离线评价脚本中使用，运行节点不加载这些坐标。

## A 需要给 B 的最少东西

1. 能看到三块标牌正面的实际相机图像；可靠识别距离和角度范围。
2. 检测器输出 agreed ID/class、真正的相机相对位姿、重投影误差及 Image 时间。
3. 确认接纳本次相机统一位置；如果改位置，同时改 SDF 与 TF。

## C 需要接 B 的最少东西

1. 仅使用 valid=true 的 mapped observations，并多帧确认。
2. 监听 odometry ERROR、传感器/TF 超时，停止不能靠“没有新消息”来认定。
3. 保存确认时刻与图像时刻；缺目标且没有 frontier 不是成功。
4. Baseline/Proposed 使用相同 B 参数与 A 感知，不给某一策略额外先验。

## 上传策略

提交新增 `members/yuxuan_lu/`。若 A 后续改过相机、轮距或 topic，先对照 integration.py 和 yaml 更新，不能假设本 ZIP 是最终主分支。
建议 PR 描述：“Add measured-wheel odometry, timestamped sign mapping and an integration launch for A's underground world; offline tests passed; ROS/Gazebo validation pending.”
