# Frontier Exploration 与 Baseline 测试入口

本目录实现在线 Frontier 提取和顺序导航测试循环。独立任务状态机、Proposed 策略、目标检测与登记集成尚未实现。Baseline 在此只是测试循环的行为规则：当前目标到达、失败或超时前，不切换目标。

## 文件
- frontier_core.py：栅格分类、墙体安全距离、Frontier 聚类、连通性过滤、候选评分。
- frontier_selector.py：两种策略共用的候选评分与访问记忆接口；不包含目标切换逻辑。
- frontier_cleanup.py：普通 Frontier 耗尽后的有界补扫选点；保持通行间距，从更远的空地观察贴墙未知格。
- baseline_explorer.py：订阅在线地图/激光/里程计与 TF，调用 Nav2 路径检查和导航，输出记录与地图快照。
- test_frontier_core.py：独立算法测试。
- start_test_scene.sh：启动与原场景隔离的 A 分支仿真。
- record_truth.py、evaluate_run.py：独立评估使用；探索程序不会读取场景真值。

## 算法
自由栅格值 0–20，未知值 -1，障碍值 >=65，其余非自由值不通行。自由栅格与未知栅格四邻接时为原始 Frontier。过滤距离墙体不足 0.23 米的边界，再按八邻接聚类，保留至少 3 个栅格的组。

在与机器人连通的安全自由区域选接近点，距边界约 0.35 米。先排除距机器人不足 0.65 米的点，再为每组边界提供最多 12 个、间隔约 0.65 米的接近点，避免只选一个近点后整组被过滤。

共用选择器以 72 条射线估计候选点周围 1.5 米内的未知面积，射线遇已知障碍停止；此范围是评分窗口，不是激光最大量程。最低估计面积 0.12 m²，评分为 `估计未知面积 / (1 + 0.5 × 已知自由空间路径长度) / (1 + 3 × 未失效的附近访问次数)`。它是近似信息价值，不保证实际扫描收益。核心函数保留的边界长度分数只作候选生成的兼容字段，运行入口最终采用共用选择器的分数。每次发目标前由 Nav2 ComputePathToPose 再次验证路径。

访问记录使用 map 坐标，不能用随 SLAM 地图扩展而变化的数组下标作身份。0.65 米内的到访会降低候选优先级；连续两次低收益（局部新增已知面积小于 0.12 m²）后暂不再选择附近目标。经过 30 秒不会清除访问历史；附近出现至少 0.20 m² 新证据才解除旧惩罚。此规则只限制选目标，允许机器人沿已访问走廊前往其他分支。未收到有效新地图时，收益记为 null，不记作零收益。失败和路径拒绝另有有界冷却。

目标结果返回后，等待新地图最多 6 秒，再记录局部地图增长并重新提取。近期目标附近 0.65 米内暂时排除 30 秒；单目标默认上限 45 秒，测试总预算默认 180 秒，均为墙钟时间。超时先请求取消，收到取消确认后再继续或结束。

普通 Frontier 耗尽时先尝试下述安全补扫；没有可用补扫点或到达补扫上限后，在 3 个不同地图回调中复查再结束。仍有普通边界但没有可用候选超过 35 秒，按不可达/无进展结束。启动未就绪、输入过期和取消未确认分别记录失败原因。这些只是测试保护，不是完整任务状态机或生产恢复策略。

## 在 Ubuntu / WSL 运行
需要已有 ROS 2 Jazzy、Nav2、SLAM、Gazebo，以及系统 Python 的 numpy/scipy。绘图评估另需 matplotlib；本机已具备。

终端一：
```bash
cd "/mnt/c/Users/1/Desktop/IR project/C_Exploration_Mission"
bash 03_src/frontiers/start_test_scene.sh
```
默认 ROS_DOMAIN_ID=89、GZ_PARTITION=ir_frontier_test，与原场景域88隔离。可在启动前设置其他域和分区；下面所有 ROS 命令须使用同一域。等待 Navigation active 后再测试。

终端二：
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=89
cd "/mnt/c/Users/1/Desktop/IR project/C_Exploration_Mission"
python3 03_src/frontiers/baseline_explorer.py --output 05_validation/results/my_frontier_test --budget 180
```
每次使用不同的输出目录，程序拒绝覆盖已有结果。机器人运动期间不要同时在 RViz 发送手动目标。输出 topic /frontier_candidates 为 MarkerArray，可在 RViz 添加显示。

算法测试：
```bash
python3 -m unittest discover -s 03_src/frontiers -p 'test_*.py' -v
```

结束仿真：先等探索退出，确认机器人停止，再在终端一 Ctrl+C。不要把原域88和测试域的 RViz 窗口混淆。

## 结果与限制
各运行输出 run.json、初始/最终 map.npy、map.json、PGM。run.json 包含目标发出和结果事件、取消确认、地图面积、轨迹、行驶距离及停止原因。已知面积包含自由与占据格，不等于真实环境覆盖率。

精度评估单独读取 Gazebo 真值与场景墙体。测试使用已知出生位姿做固定对齐：world_x=map_x-2，world_y=map_y；这不是通用 world/map TF 接口。轨迹按模拟时间匹配，最大时间差 0.3 秒。墙体误差只评价已观测占据格与墙面的贴合，不能证明未观测区域或整图准确性。当前使用 A 场景的里程计，不代表 B 的自定义里程计已经验证。

本轮完整结果和已知问题见 ../../05_validation/results/frontier_validation.md。日志保留失败，不能把到时间预算结束算作完整探索成功。

## TF 修复后的较长验证

启动脚本现使用 04_config/frontier_nav_tf.yaml，其中 SLAM restamp_tf=true、transform_timeout=2.0；原 Nav2 参数保留。已有旧场景需重启才能加载。详细原因和限制见 ../../04_config/TF_FIX_NOTES.md。

可在运行命令中增加 --budget 600 --goal-timeout 60，用10分钟墙钟上限检查是否自然耗尽 Frontier。时间预算不等于探索完成，必须查看停止原因和独立覆盖率。

TF修复后的结果见 ../../05_validation/results/tf_fix_validation.md。evaluate_coverage.py 仅用于离线评估场景内部覆盖率，不为机器人提供目标。

## 两种策略以后的共用接口

每次运行创建独立 `FrontierSelector()`，不可跨实验保留记忆。`select(grid, resolution, origin, robot_xy, now)` 返回排序候选与过滤原因；`begin` 保存到访前局部证据，`finish` 接收到访后地图和结果，`defer` 处理路径拒绝的短期冷却。`FrontierSettings` 集中定义公共阈值，运行记录保存实际值。输入不得包含场景真值或目标真值坐标。

当前仅顺序测试循环接入此接口。未来两种策略必须共用这些设置、收益定义和更新规则，区别放在“何时重新评估/是否中途切换”，不在 Frontier 评分中另加 Proposed 专属优化。未到达的中途切换不能标成成功到访。正式实验前通过预实验冻结公共参数。

`evaluate_efficiency.py` 离线统计路线再次经过 0.25 米栅格的长度、附近目标重复次数和低收益到访。重复路段包含必要回程，不等同于无效路线。此次修改与验证见 [共用 Frontier 优化报告](../../05_validation/results/shared_frontier_validation.md)。

## 安全收尾观测

普通 Frontier 聚类为零时进行收尾补扫；也允许在完成一个导航目标后，顺路观察已知墙边的小缺口。直接邻接在线自由格的未知格是观测对象，机器人不会以这些贴墙格作为导航目标。候选必须位于已知自由空间、与机器人按原 0.23 m 通行间距连通，且候选自身距已知障碍至少 0.35 m。Nav2 仍需验证路径。

在目标 1.5 m 内检查视线；超覆盖栅格射线要求终点以前都是已知自由格，禁止穿墙或从两块斜对角障碍中间偷看。候选以可见未知格面积 / (1 + 已知路径长度) 排序，不使用场景真值。最多尝试 6 个收尾点，同一 0.8 m 邻域最多一次；连续两次失败、缺少有效新地图或局部增长不足 0.01 m² 后停止补扫。局部证据采用 0.05 m 探针，普通探索仍用 0.1 m 探针。

效率优化后，通过成本检查的候选按“已知安全路径 3 m 内优先”分层，同层仍按上述收益/距离评分。正常探索准备前往至少 4 m 外的候选时，可先做一次顺路补扫：只观察已知障碍 0.23 m 内的未知边缘、补扫点在 3 m 路程内，且按当前在线地图计算 `机器人→补扫点→原下一目标` 相对直接路径的预计额外路程不超过 1 m。使用已知安全栅格路径长度，不能拿穿墙的直线距离代替。该限制是选点时估计；到访后地图与下一目标可能改变，不承诺实际全程额外距离必然不超过 1 m。

顺路补扫最多 2 次，计入原来的总计 6 次上限，保留其余次数用于终段；不在活动导航目标途中切换。正常探索取得至少 0.20 m² 新局部证据后可清除连续补扫无进展计数，但不会清除总次数或已尝试邻域。日志 `opportunistic=true` 标记顺路补扫；`pre_cleanup` 是首次任何补扫前快照，`pre_terminal_cleanup` 是普通 Frontier 耗尽后首次补扫快照，两者不应混用。统计全部补扫的实际里程，而不是只计算终段里程。

第一版效率优化在环形图复现长回程，三次完整结果（含较差运行）见 [补扫效率报告](../../05_validation/results/cleanup_efficiency_validation.md)。用户随后明确验收口径为“可达区域保持 100%，贴墙覆盖差异如实报告”。当前版本增加以下成本限制，正式实验前仍需保留多次验证证据。

- 只对贴近已知障碍的补扫应用成本门槛：预期收益小于 0.12 m² 且已知路径超过 4 m 时跳过；贴墙补扫另共用 10 m 的行程预算，包含顺路补扫。
- `protects_open_unknown=true` 表示候选可见的未知格中，有格子距在线已知障碍至少 0.23 m。这类可能补充开放区域覆盖的候选，以及全部常规 Frontier，不受上述成本限制。这个标记是保守的在线估计，不是读取真值后宣称该区域一定可达。
- 先按安全栅格路径检查，再按 Nav2 返回的完整路径长度复核；到访后通过 `finish(..., travel_m=实际里程计增量)` 计入预算，包括失败导航已走的距离。未来两种策略必须同样传入实际行程。单次执行期间重规划可能导致实际里程超过预估，因此预算是发出目标前的限制，并非运行中强制急停的硬上限。
- 日志记录成本过滤数量、已用贴墙补扫里程、受保护的候选，以及 `cleanup_cost_rejected`。停止原因 `cleanup_cost_limit` 只说明剩余候选受成本约束，不代表覆盖已达标；仍需离线报告可达区域和室内覆盖率。

当前成本限制版的两图复测均达到用户确认的可达区域 100% 标准；贴墙差异和历史较差运行继续保留。详见 [成本限制版验证报告](../../05_validation/results/bounded_cleanup_validation.md)。这两次仿真不代替正式实验中的多次、固定条件验证。

运行日志中 `kind=cleanup` 标识补扫，首次补扫前保存 `pre_cleanup_map.*`。退出原因区分候选耗尽、次数上限及无进展上限，不能据退出原因宣称真实地图 100% 覆盖。贴墙未知可能位于 SLAM 墙线之后，几何参考覆盖率会受配准与栅格化影响；不能通过降低安全距离、使用真值选点或把未知格强制填成自由格来提高指标。补扫可能增加必要回程，应同时报告覆盖收益和额外里程。详见 [收尾覆盖率验证](../../05_validation/results/cleanup_validation.md)。

## 其余两张地图的验证

在项目根目录运行以下命令；`loop` 对应环形地图，`obstacles` 对应带障碍物环形地图。脚本使用同一 `frontier_nav_tf.yaml`，出生位置均为 world `(-4.5, 0)`，打开 Gazebo 和 RViz。每次只运行一张；下面两条命令在各自终端运行，ROS 域必须一致。

```bash
export ROS_DOMAIN_ID=98 GZ_PARTITION=ir_obstacles_validation
bash C_Exploration_Mission/03_src/frontiers/start_layout_test.sh obstacles
```

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=98
python3 C_Exploration_Mission/03_src/frontiers/baseline_explorer.py \
  --output C_Exploration_Mission/05_validation/results/my_obstacles_run \
  --budget 600 --goal-timeout 60
```

独立真值记录需要在探索前启动，使用与场景相同的 `GZ_PARTITION`：

```bash
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=ir_obstacles_validation
python3 C_Exploration_Mission/03_src/frontiers/record_truth.py \
  C_Exploration_Mission/05_validation/results/my_obstacles_truth.jsonl 680
```

结束后使用新的通用环形布局评估器：

```bash
python3 C_Exploration_Mission/03_src/frontiers/evaluate_layout.py \
  C_Exploration_Mission/05_validation/results/my_obstacles_run \
  sheng_lin/simulation/config/underground_loop_obstacles.sdf.xacro \
  --truth C_Exploration_Mission/05_validation/results/my_obstacles_truth.jsonl
```

本评估器纳入所有静态碰撞物，排除中心封闭岛；水平管道采用地面投影。默认固定对齐 `world_x=map_x-4.5, world_y=map_y`，不能套用第一张地图的 `-2` 平移。旧 `evaluate_coverage.py` / `evaluate_run.py` / `evaluate_clearance.py` 的命令行仍为第一张分支地图专用，不用于环形地图。本轮只验证现有共享算法，未按新地图调整探索阈值。结果与限制见 [两张布局验证报告](../../05_validation/results/two_layouts_validation.md)。
## 新堵塞布局的纯后台测试

2026-11-18 从 A 分支下载 underground_blocked 场景，用现有算法和参数完成两次独立后台测试。首轮安全检查提前退出，复测可达覆盖 100%；失败、导航恢复和覆盖差异均保留，详见 [后台测试报告](../../05_validation/results/blocked_headless_validation.md)。
测试运行器位于 ../../06_experiments/run_blocked_headless.py，禁用 Gazebo GUI 和 RViz，真值仅用于离线评估，结束后自动停止本轮进程。原算法代码与参数未修改。
