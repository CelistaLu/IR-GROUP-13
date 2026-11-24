"""Build the local validation report from preserved measurements."""
import json
from pathlib import Path

c = Path(__file__).resolve().parents[1]
results = c / '05_validation/results'
folders = [results / f'blocked_20261118_run{i}' for i in (1,2)]
metrics = [json.loads((p/'exploration/final_layout_evaluation.json').read_text()) for p in folders]
audits = [json.loads((p/'diagnostics.json').read_text()) for p in folders]
protocol = json.loads((folders[0]/'inputs/protocol.json').read_text())
def pair(fn): return ' | '.join(str(fn(m,a)) for m,a in zip(metrics,audits))
rows = [
    ('可达中心区域已知覆盖率', lambda m,a: f"{m['reachable_center_known_fraction']:.4%}"),
    ('可达中心区域被标为自由的比例', lambda m,a: f"{a['reachable_center_free_fraction']:.4%}"),
    ('出生点连通室内区域覆盖率（含贴墙）', lambda m,a: f"{m['interior_known_fraction']:.4%}"),
    ('可达区域残余未知面积', lambda m,a: f"{m['unknown_reachable_center_area_m2']:.4f} m²"),
    ('室内残余未知面积', lambda m,a: f"{m['interior_unknown_area_m2']:.4f} m²"),
    ('最后位姿采样时刻（近似运行时长）', lambda m,a: f"{m['efficiency']['duration_s']:.2f} s"),
    ('里程计总行程', lambda m,a: f"{m['efficiency']['odom_distance_m']:.2f} m"),
    ('导航成功 / 发出', lambda m,a: f"{m['goals_succeeded']} / {a['goals_sent']}"),
    ('导航失败 / 取消 / 活动目标重叠', lambda m,a: f"{m['goals_failed']} / {m['goals_cancelled']} / {m['overlapping_goals']}"),
    ('补扫行程', lambda m,a: f"{m['efficiency']['cleanup_travel_m']:.2f} m"),
    ('重复路段比例（含必要回程）', lambda m,a: f"{m['efficiency']['revisited_cell_distance_fraction']:.2%}"),
    ('定位 RMSE', lambda m,a: f"{m['pose_rmse_m']*100:.2f} cm"),
    ('匹配真值位姿样本', lambda m,a: m['matched_pose_samples']),
    ('已观测占据格到碰撞表面距离 P95', lambda m,a: f"{a['observed_occupied_to_collision_surface_p95_m']*100:.2f} cm"),
    ('真值采样最小中心障碍间距', lambda m,a: f"{m['sampled_minimum_centre_clearance_m']*100:.2f} cm"),
    ('低于 23 cm 的真值采样比例', lambda m,a: f"{m['sampled_fraction_below_0_23m']:.2%}"),
    ('导航阶段 TF 转换异常日志条数', lambda m,a: a['navigation_tf_exception_lines']),
    ('worldToMap 错误日志条数', lambda m,a: a['world_to_map_error_lines']),
    ('控制器 Failed to make progress 日志条数', lambda m,a: a['failed_progress_lines']),
    ('停止后速度样本数', lambda m,a: a['zero_speed_sample_count']),
    ('停止后最大绝对线速度 / 角速度', lambda m,a: f"{a['stopped_max_abs_linear']} / {a['stopped_max_abs_angular']}"),
    ('停止原因', lambda m,a: f"`{m['termination']}`"),
]
table = '\n'.join(f'| {label} | {pair(fn)} |' for label,fn in rows)
text = f'''# 半封闭堵塞场景 Frontier 与 SLAM 后台验证

日期：2026-11-18，Europe/London。测试对象为用户当前已有的共用 Frontier、顺序 Baseline 测试循环和 SLAM 配置，不包含任务状态机、目标识别或 Proposed。

## 结论

已下载 A 分支新增的堵塞场景，完成两次从出生点启动的独立后台测试。首轮因安全自由区域检查提前终止，可达覆盖仅 {metrics[0]['reachable_center_known_fraction']:.2%}；保留该失败后，用同样代码和参数进行复测，第二轮可达覆盖为 {metrics[1]['reachable_center_known_fraction']:.2%}，停止原因为 `{metrics[1]['termination']}`。不能据单次较好结果或导航目标成功率宣称新场景探索稳定通过。

## 来源和条件

- 仓库：[CelistaLu/IR-GROUP-13，features/A_simulation](https://github.com/CelistaLu/IR-GROUP-13/tree/features/A_simulation)。下载提交：`{protocol['commit']}`。
- 独立下载目录：`sheng_lin/A_simulation_20261118`，保留旧 `sheng_lin/simulation` 本机适配。
- 场景：`members/sheng_lin/simulation/config/underground_blocked.sdf.xacro`；出生 world 坐标 `(-4.5,0)`、yaw=0。
- 600 s 墙钟预算，60 s 单目标时限，0.23 m 通行间距、0.35 m 补扫点间距，所有原有 Frontier 参数不变。
- 在线 SLAM：`frontier_nav_tf.yaml`，restamp_tf=true、transform_timeout=2.0，MPPI transform_tolerance=0.5；运行中通过参数服务核验。
- `headless:=True`、`use_rviz:=False`；没有打开 Gazebo GUI、RViz 或进行桌面操作。ROS_DOMAIN_ID=108，每轮独立 GZ_PARTITION。
- 为离线记录真值，在测试专用世界副本中保留 SceneBroadcaster 插件；原仓库在 headless 时会禁用它。碰撞/视觉几何未改，原场景未修改。真值只供评估，探索节点不读取。
- 未固定随机种子，两轮不构成正式配对实验。首轮出现异常后增加复测，没有丢弃首轮，也没有为新图调整算法。
- 仿真前现有 Frontier 单元测试 41 项全部通过；两轮源码与参数 SHA256 复核均未变化。

## 地图和覆盖口径

新场景不是外边界敞开的无限地图，而是外围仍封闭、内部通道部分堵塞。新增 blocked_ring 封住下环路，blocked_north_branch 隔离北侧阀门，partial_rubble 留下窄通道。静态碰撞几何共 49 个模型/碰撞记录。

参考面积采用 0.05 m 栅格：出生点连通室内地面 62.2025 m²；经 0.23 m 障碍间距过滤后，机器人中心可达区域 44.9475 m²。中心封闭岛、碰撞物以及北侧隔离区不计入可达分母。北侧 VALVE 的 world `(0,5.1)` 经几何连通检查不可达，不得因其未被探索就判定可达覆盖不足，也不能因此宣称识别任务已完成。

已知覆盖包含已知自由和占据格，另列可达区域自由分类比例。固定出生点配准 `world_x=map_x-4.5, world_y=map_y`，不拟合修正偏差；真值位姿按模拟时间匹配，最大时间差 0.3 s。占据格表面误差是单向已观测误差，不代表未扫描区域准确性；安全指标是离散中心采样，不是连续车体碰撞证明。

## 测量结果

| 指标 | 首轮 | 复测 |
| --- | ---: | ---: |
{table}

时间口径说明：旧 `evaluate_layout.py` 的 `elapsed_stop_s` 实际取最后一条事件时间，不是严格的程序退出时间。复测最后到访事件在 313.665 s，之后仍执行约 35 s 无候选复查；本表采用最后位姿采样时间约 349.69 s 表示运行时长，不能将 313.665 s 报作结束耗时。

复测停止时仍有一个包含 3 个安全边界格的小簇，但没有可用接近点，最终按无候选/无进展上限结束。独立评估显示参考可达区域已知且被分类为自由的比例均为 100%，残余 0.8275 m² 未知位于贴墙区域，距参考障碍最多约 0.178 m。该结果不表示每个格子已知或标志识别任务完成。复测日志还出现 4 条控制器无进展错误，目标最终全部成功，因此不能把 15/15 写成运行过程完全无异常。

## 提前终止诊断

首轮停止于 `robot_not_in_safe_free_space`，不是正常 Frontier 耗尽。最后日志位姿约 map `(3.868,-2.689)`、world `(-0.632,-2.689)`；回放最终地图，该处栅格值为 0（自由），但在线障碍间距约 0.22361 m，低于 0.23 m。最近满足间距的安全格中心距最后位姿约 0.035 m。代码在连通起点不满足安全条件时直接退出，没有等待重新观测或调用恢复。这解释了为何到达目标后仍可能提前停止。

上述回放使用最后采样位姿和最终地图，并非终止判断的严格同步快照；因此将其作为支持性诊断，不把全部差异归因于单一原因。首轮独立真值样本最小中心间距约 0.29554 m，说明在线栅格间距与真实几何间距存在差异。不要通过降低安全阈值或把未知格强制填成自由来消除告警。

首轮还发生一次 error=102 的导航失败，对应控制器 TF 外推异常两条日志，之后探索继续。已有 TF 配置在这次新场景中仍不能保证绝无异常。

## 后续建议

优先研究机器人当前栅格不满足安全条件时的有界重观测/恢复流程，并记录触发瞬间同步地图、位姿和间距；保留 0.23 m 通行约束。另排查本次 TF 延迟，再以固定条件、多次重复运行验证新场景。上述为建议，本轮没有修改 Frontier 算法、状态机或导航阈值。

## 复现与证据

在 Ubuntu 终端执行（每次使用新的输出目录名）：

```bash
source /opt/ros/jazzy/setup.bash
python3 "/mnt/c/Users/1/Desktop/IR project/C_Exploration_Mission/06_experiments/run_blocked_headless.py" blocked_new_run
```

运行器自动启动后台场景、核验参数、记录真值、运行探索、测量停止速度、停止本轮进程并评估。输出目录已存在时拒绝覆盖。
'''
for i,p in enumerate(folders,1):
    name=p.name
    text += f'''
### 第 {i} 轮证据

- [条件与源码哈希]({name}/inputs/protocol.json)、[参考几何]({name}/inputs/reference_geometry.json)、[运行参数]({name}/tf_parameters.json)。
- [运行数据]({name}/exploration/run.json)、[覆盖与定位指标]({name}/exploration/final_layout_evaluation.json)、[补充诊断]({name}/diagnostics.json)。
- [场景日志]({name}/scene.log)、[探索日志]({name}/explorer.log)、[真值记录]({name}/truth.jsonl)、[停止速度]({name}/stopped_velocity.json)、[进程与哈希复核]({name}/process_status.json)。

![第 {i} 轮覆盖与轨迹]({name}/exploration/final_layout.png)
'''
(results/'blocked_headless_validation.md').write_text(text, encoding='utf-8')
print(results/'blocked_headless_validation.md')
