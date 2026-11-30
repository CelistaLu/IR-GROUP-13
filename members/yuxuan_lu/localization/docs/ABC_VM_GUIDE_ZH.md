# Ubuntu 虚拟机复现 ABC 分叉图整轮联调

目前已核实云端成功。虚拟机要实际跑完并检查输出后，才能说该环境也复现成功。
本次是 baseline 单图联调，不计入正式 baseline/proposed 对比数据。

## 1. 环境与运行方式

适用：现有 Ubuntu 24.04 + ROS 2 Jazzy。以下代码块在同一个 Ubuntu 终端按顺序执行。
脚本默认后台运行 Gazebo 相机渲染，不打开 Gazebo/RViz 窗口；会保留真实渲染图像、
检测、轨迹、任务状态和最终地图。一次只运行一轮该联调（ROS domain 211）。

## 2. 补齐依赖

现有环境已有 rosdep、colcon 和 ROS 软件源。执行：

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git xvfb xauth libgl1-mesa-dri python3-numpy python3-scipy python3-yaml python3-opencv ros-jazzy-cv-bridge ros-jazzy-message-filters
```

## 3. 下载独立的联调代码

会新建带时间编号的代码目录，保留已有工作目录。首次 GitHub 拉取若提示认证，使用
自己的现有 GitHub 登录方式；认证报错时先处理这一阶段。

```bash
ABC_STAMP="$(date +%Y%m%d_%H%M%S)"
ABC_SOURCE_DIR="$HOME/G13_ABC_source_$ABC_STAMP"
ABC_RUN_DIR="$HOME/G13_ABC_run_$ABC_STAMP"
git clone --filter=blob:none --single-branch --branch feature/b-abc-full-integration https://github.com/CelistaLu/IR-GROUP-13.git "$ABC_SOURCE_DIR"
cd "$ABC_SOURCE_DIR"
git fetch --no-tags --depth=1 --filter=blob:none origin ea4a210d1a1e2c88aa603d8e402f8e90d78812e9 b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b
cd members/yuxuan_lu/localization
ABC_DEPS_DIR="$ABC_SOURCE_DIR/abc_dependency_sources"
mkdir -p "$ABC_DEPS_DIR"
git -C "$ABC_SOURCE_DIR" archive b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b 03_src/ros/g13_mission | tar -x -C "$ABC_DEPS_DIR"
rosdep update --rosdistro jazzy
rosdep install --from-paths src "$ABC_DEPS_DIR/03_src/ros/g13_mission" --ignore-src --rosdistro jazzy -r -y
printf '代码目录：%s\n运行目录：%s\n' "$ABC_SOURCE_DIR" "$ABC_RUN_DIR"
```

固定的 A/C 提交只用于物化本轮的独立源码，不会合并到原工作目录。
运行目录由脚本创建，保持 `$ABC_RUN_DIR` 尚不存在。

## 4. 启动

```bash
bash scripts/start_abc_local.sh "$ABC_RUN_DIR"
```

该入口会提取锁定版本、编译 B+C、运行 77 项 B 离线测试、准备单检测器入口、
启动原始分叉图和 baseline，最后保存记录。A 的检测 ID 为空，B 原样转发，
C 使用 class_position 生成实例编号。沿用 C 已测过的 Spin 0.5 rad/s，SLAM 用 B 默认值。

控制台会定期出现 `ABC progress`。云端任务用时 134.595 秒是仿真时间，虚拟机的现实
等待时间可能不同。中途出现错误时，保留首个报错及本轮目录，勿覆盖这次记录。

## 5. 结束后检查

仍在同一个终端运行：

```bash
python3 - "$ABC_RUN_DIR" <<'PY'
from pathlib import Path
import json, sys
p = Path(sys.argv[1])
s = json.loads((p/'C/results/abc_branch_01/summary.json').read_text())
m = json.loads((p/'results/abc_branch_01/b_telemetry/abc_branch_01/metadata.json').read_text())
print('任务完成：', s['completed'])
print('结束原因：', s['termination_reason'])
print('已登记：', s['registered_ids'])
print('各类登记数量：', s['registered_class_counts'])
print('缺失类别数量：', s['missing_class_counts'])
print('停稳核验：', s['verified_stop'])
print('动作全部结束：', s['all_actions_terminal'])
print('记录器：', m['status'])
print('数据目录：', p)
assert s['completed'] and s['verified_stop'] and s['all_actions_terminal']
assert s['registered_class_counts'] == {'ELECTRIC':1, 'EXIT':1, 'VALVE':1}
assert m['status'] == 'closed'
print('分叉图整轮任务检查通过')
PY
```

将这段输出用于确认虚拟机结果。任务完成应为 True，结束原因为
`all_required_ids_registered`，三类各一条，停稳和动作结束均为 True，记录器 closed。
不要求路径、用时、检测帧数与云端完全一致；这是未控制随机种子的复现。

## 6. 文件位置

- `$ABC_RUN_DIR/C/results/abc_branch_01/summary.json`：任务摘要。
- 同目录 `targets.csv`、`targets.json`、`final_map.pgm`：最终登记和地图。
- `$ABC_RUN_DIR/results/abc_branch_01/images/`：A 保存的相机证据。
- `$ABC_RUN_DIR/results/abc_branch_01/`：启动、检测、任务、参数日志。
- 其下 `b_telemetry/abc_branch_01/`：B 的原始 CSV 和 metadata。
- `$ABC_RUN_DIR/results/abc_branch_01_diagnostic/events.jsonl`：被动探针记录。

该任务检查确认找牌、停稳及记录器关闭。TF 告警、失败重试、同类实例关联及位置误差
仍需按原始记录审查。云端 10 cm 离线门槛是诊断口径，正式评分阈值尚未冻结。

## 7. 可以发群的消息

虚拟机尚未跑完时：

> 我这边已经把 A 最新连续检测、B 的空 ID 接收和 C 最新 baseline 接起来，在云端用分叉图完整跑通了一轮。3 块牌全部确认，导航 3/3 成功，这次没有 TF 外推报错，最后停稳和日志关闭也都正常。版本、启动入口和记录已经上传 PR #7，我接着做虚拟机复现。接下来 D 可以按这套版本复测，C 优先推进 proposed，之后再测环形和堵塞图。

仅在上面的虚拟机任务检查通过、相关日志核实后，再改为：

> 我这边已经把最新版 A、B、C 在云端和我的虚拟机上都复现跑通了，分叉图 3 块牌全部确认，最后停稳和日志关闭正常。版本、启动入口和记录已经上传 PR #7。接下来先按这套版本继续复测，C 推进 proposed，再做环形、堵塞图和后续正式对比。

只把实际核对过的导航/TF 数字加入虚拟机消息；云端零错误不能代替虚拟机日志检查。

