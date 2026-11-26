"""Render the descriptive report from retained analysis; no simulator interaction."""
from collections import Counter
import json
from pathlib import Path
import statistics

root = Path(__file__).resolve().parents[1]
data = json.loads((root/'analysis.json').read_text(encoding='utf-8'))
provenance = json.loads((root/'provenance.json').read_text(encoding='utf-8'))
rows = data['runs']
formal = [r for r in rows if not r['diagnostic'] and not r['needs_review']]
diagnostic = [r for r in rows if r['diagnostic']]
out = []
def add(text=''):
    out.append(text)
def table(headers, values):
    add('| '+' | '.join(headers)+' |')
    add('| '+' | '.join('---' for _ in headers)+' |')
    for row in values:
        add('| '+' | '.join(str(x).replace('|', '/') for x in row)+' |')
    add()
def num(value, digits=3):
    return '未测量' if value is None else f'{value:.{digits}f}'
def span(stats, digits=3):
    return '未测量' if not stats.get('n') else f"{num(stats['median'], digits)} [{num(stats['min'], digits)}, {num(stats['max'], digits)}]"
def runlink(r):
    return f"[{r['run_id']}]({r['run_id']}/experiment_check.json)"

add('# 分支地图 SLAM 参数与导航 TF 失败对比')
add()
add('日期：2026-11-26（Europe/London）。本实验是同一 B 轮式里程计链路下的描述性预实验；每组 3 次正式运行，另各 1 次诊断运行。随机种子不受控，不进行统计显著性检验。')
add()
add('## 1. 实验条件、版本与重编检查')
add()
add('仅通过 `scripts/rebuild.sh` 重编 `g13_mission`。36 个安装源码/数据文件与源文件逐一 SHA256 一致，无多余安装 Python 文件。四组测试为 **60 + 41 + 16 + 42 = 159 项通过，0 失败、0 跳过**，全部通过后才启动仿真。详见 [构建日志](build.log)、[安装逐文件核对](installed_files.json)、[测试结果](unit_suites.json)。')
add()
add('B 使用现有 11-24 工作区 `f688e69248e4e1028f13c06395b59ae8b329467d`；仿真使用该快照内 A 的 `members/sheng_lin/simulation` 资产。A 视觉副本版本为 `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`，本次无检测，未启动视觉节点。C 为 11-26“确认后才建立实例”的本地源码，逐文件散列在 [provenance.json](provenance.json)，未创建提交。')
add()
add('固定条件：branch、Baseline、trust_id、原 `config/mission.yaml` 默认值、B 轮式里程计、无头运行。每次独立 ROS domain，按 default/restamp 交替；两个条件都显式传 `--slam-params-file`。原运行脚本仅增加 `--log-root`，默认目录不变，见 [脚本差异](run_live_test.diff)。诊断订阅器仅在额外诊断运行中启动。')
add()
table(['条件', '文件', 'restamp_tf', 'transform_timeout', 'SHA256'], [
    ['default', '[原样副本](inputs/slam_b_default.yaml)', '文件未声明；读回 false', '0.2', provenance['slam_files']['slam_b_default.yaml']['sha256']],
    ['restamp', '[两项覆盖](inputs/slam_restamp.yaml)', 'true', '2.0', provenance['slam_files']['slam_restamp.yaml']['sha256']]])
add('两文件的完整差异如下；YAML 语义比较确认仅这两项不同。map_update_interval=1.0、minimum_time_interval=0.1、transform_publish_period=0.02 等均未改变。')
add()
add('```diff\n'+(root/'slam_params.diff').read_text().rstrip()+'\n```')
add()
table(['顺序', '运行', '用途', '实际 restamp_tf', '实际 timeout', '参数有效'], [
    [i, runlink(r), '诊断，不纳入汇总' if r['diagnostic'] else '正式',
     str(r['actual_parameters'].get('restamp_tf')).lower(), r['actual_parameters'].get('transform_timeout'),
     '是' if r['valid_parameters'] and r.get('slam_hash_matches_b') else '否'] for i, r in enumerate(rows, 1)])
add('每次原始参数读回文件为对应日志目录的 `selected_actual_params.json`。C 的 `run_context.json` SLAM 哈希与 B 记录器元数据逐次核对；命令与顺序见 [run_order.jsonl](run_order.jsonl)。')
add()
add('世界、导航参数、定位参数和清单的 B 元数据哈希跨运行一致。生成的机器人 SDF 原始哈希含每次临时文件路径，因此会不同；[离线重放检查](robot_hash_replay/result.json)与[差异](robot_hash_replay/generated_robot.diff)验证了相同输入在不同目录展开时仅 xacro 注释改变，去除注释后的 XML 相同。所有 A/B 源文件均未改变。')
add()
add('## 2. 每次运行结果与正式运行汇总')
add()
add('所有时间为任务启动至结果保存的仿真秒；距离为 B 轮式里程计累计值。成功/中止/主动取消按 NavigateToPose 终态计数，旋转扫描不计入导航目标数。`102` 是中止数的子集；主动取消不混入错误中止率。')
add()
table(['运行', '结束原因', '验证停稳', '时间 s', '距离 m', '发出', '成功', '中止（错误码）', '主动取消', '恢复次数'], [
    [runlink(r), r['termination_reason'], '是' if r['verified_stop'] else '否', num(r['elapsed_sim_s']), num(r['distance_m']),
     r['goals_sent'], r['goals_succeeded'], f"{r['goals_aborted']} ({r['aborted_by_error'] or '无'})", r['goals_cancelled'], r['recoveries']] for r in rows])
add('`exploration_exhausted_incomplete` 是无检测探索的预期终止；`recovery_limit` 是实际任务失败，仍作为有效实验结果纳入。C 原始输出保留在 `C_Exploration_Mission/results/<run_id>/`。')
add()
table(['运行', '室内已知格 %', '可达中心 %', 'future 日志条数', 'past 日志条数', 'data too old 条数'], [
    [runlink(r), num(r.get('interior_known_pct')), num(r.get('reachable_known_pct')), r['tf_future'], r['tf_past'], r['tf_data_too_old']] for r in rows])
add('覆盖率复用 `03_src/frontiers/evaluate_coverage.py`，与 11-24 的 `c_branch_b_default_06` 完全相同：参考栅格 0.05 m、可达中心距墙至少 0.23 m、固定出生点坐标对齐；仅运行结束后读取墙体几何。每次的 `final_coverage.json/png` 与 `coverage_evaluation.log` 已保存。')
add()
labels = {'elapsed_sim_s':'仿真用时 s', 'distance_m':'距离 m', 'goals_sent':'发出目标数',
    'goals_succeeded':'成功目标数', 'goals_aborted':'中止目标数', 'goals_tf102':'102 中止数', 'goals_cancelled':'主动取消数',
    'tf_future':'future 日志条数', 'tf_past':'past 日志条数', 'tf_data_too_old':'data too old 条数',
    'interior_known_pct':'室内已知格 %', 'reachable_known_pct':'可达中心 %', 'poses_rows':'B 位姿总行数',
    'poses_invalid':'B 地图位姿无效总行数', 'mission_pose_invalid_pct':'任务窗口地图位姿无效率 %', 'recoveries':'恢复次数'}
add('正式运行的 **中位数 [最小值, 最大值]**（每组 n=3；诊断运行不纳入）：')
add()
table(['指标', 'default', 'restamp'], [[label]+[span(data['formal_summary'][condition]['metrics'][key])
    for condition in ['default', 'restamp']] for key, label in labels.items()])
table(['条件', '正式运行数', '发出/成功/中止/主动取消', '102 / 未主动取消的终态目标'], [
    [condition, data['formal_summary'][condition]['n'],
     '/'.join(str(data['formal_summary'][condition]['pooled'][key]) for key in ['goals_sent','goals_succeeded','goals_aborted','goals_cancelled']),
     str(data['formal_summary'][condition]['pooled']['goals_tf102'])+'/'+str(
         data['formal_summary'][condition]['pooled']['goals_succeeded']+data['formal_summary'][condition]['pooled']['goals_aborted'])]
    for condition in ['default', 'restamp']])
add('一个运行内的目标并非独立样本，路线也会因失败/恢复而改变；汇总目标比例仅描述本次运行，不作为统计检验。')
add()
add('## 3. TF 日志：按节点与方向计数，以及每次时间差')
add()
add('以下按原始日志行计数，不把“无法转换目标位姿”等后续消息再算作一次 102 中止。启动等待也可能以 INFO 输出 `tf error`，会保留并在明细中标记阶段；因此 past 总数不等于任务期间导航失败数。')
add()
node_types = sorted({key for r in rows for key in r['tf_counts_by_node_type']})
table(['节点:类型', 'default 正式合计', 'restamp 正式合计', 'default 诊断', 'restamp 诊断'], [
    [key]+[sum(r['tf_counts_by_node_type'].get(key, 0) for r in rows if r['condition']==condition and r['diagnostic']==diag)
           for diag, condition in [(False,'default'),(False,'restamp'),(True,'default'),(True,'restamp')]] for key in node_types])
lag_rows = []
for r in rows:
    for event in r['tf_events']:
        if 'lag_ms' not in event:
            continue
        t = event['requested_sim_s']
        phase = '启动前' if t < r['summary']['start_sim_time'] else ('任务中' if t <= r['summary']['end_sim_time'] else '任务后')
        lag_rows.append([f"[{r['run_id']}:{event['line']}]({r['run_id']}/launch.log)", event['node'],
            event['type']+'/'+event['severity'], phase, num(t,6), num(event['available_sim_s'],6),
            num(event['lag_ms']), ' → '.join(event.get('lookup_frames', [])) or '见相邻原始日志'])
table(['运行:行号', '节点', '方向/级别', '阶段', '请求时间 s', '最新/最早 TF s', '时间差 ms', '查询帧'], lag_rows)
add('future 的差值为请求时间−最新 TF；past 为最早 TF−请求时间；age_detail 为 Data time−Transform time。这里的差值是查询所缺时间覆盖，不是独立测得的网络传输延迟。')
add()
add('其他 ERROR/FATAL 类型及行为失败 WARN（包括 Spin 碰撞预警、导航失败后续输出和关闭期进程错误）如下；完整逐行内容在 [analysis.json](analysis.json)。')
add()
other_keys = sorted({key for r in rows for key in r['other_errors_grouped']})
table(['节点与归一化消息', 'default 正式', 'restamp 正式', '诊断合计'], [[key]+[
    sum(r['other_errors_grouped'].get(key,0) for r in rows if r['condition']==condition and not r['diagnostic'])
    for condition in ['default','restamp']]+[sum(r['other_errors_grouped'].get(key,0) for r in diagnostic)] for key in other_keys])
filter_keys = sorted({key for r in rows for key in r['filter_counts']})
table(['TF 消息过滤器信息', 'default 正式', 'restamp 正式', '诊断合计'], [[key]+[
    sum(r['filter_counts'].get(key,0) for r in rows if r['condition']==condition and not r['diagnostic'])
    for condition in ['default','restamp']]+[sum(r['filter_counts'].get(key,0) for r in diagnostic)] for key in filter_keys])
add('过滤器 queue_full / before_cache 信息与显式 TF 外推异常分开统计，不能逐条等同为导航失败。')
add()
add('## 4. 两次独立诊断：各 TF 段的接收时间与时间戳之差')
add()
add('诊断脚本 [tf_receipt_probe.py](tools/tf_receipt_probe.py) 只被动订阅动态 `/tf`（以及 ROS 仿真时钟 `/clock`）；不查询 TF、不发布控制、不读取真值。接收时间取探针回调内 ROS 仿真时间，逐条保留原始值。为排除启动/关闭阶段，下表使用 C 任务 start_sim_time 至 end_sim_time 的窗口，完整启动期统计另存 analysis.json。')
add()
add('定义：**有符号时间戳年龄 = 收到时的仿真时间 − TF 时间戳**。负值表示该 TF 带未来时间戳，不能解释成负网络延迟或更高定位精度；探针自身调度也影响该测量。')
add()
diag_rows = []
for r in diagnostic:
    for edge, stats in r.get('tf_receipt_diagnostic', {}).items():
        values = stats['mission_window_ms']
        diag_rows.append([runlink(r), edge, values['n'], num(values.get('mean')), num(values.get('max')),
            num(values.get('min')), num(values.get('median')), num(values.get('p95')), values.get('positive_age_count'), values.get('future_dated_count')])
table(['运行', 'TF 段', '样本', '平均 ms', '最大 ms', '最小 ms', '中位数 ms', 'P95 ms', '正年龄样本', '未来戳样本'], diag_rows)
add('补充列出相邻 TF 接收回调的最大间隔，防止把“收到时的年龄很小”误解成发布/接收始终连续；单调墙钟仅作探针诊断，不参与任务预算。')
add()
table(['诊断运行', 'TF 段', '最大仿真接收间隔 ms', '最大墙钟接收间隔 ms'], [
    [runlink(r), edge, num(stats['sim_receipt_gap_ms'].get('max')), num(stats['wall_receipt_gap_ms'].get('max'))]
    for r in diagnostic for edge, stats in r.get('tf_receipt_diagnostic', {}).items()])
table(['诊断运行', 'TF 段', '最长间隔前/后接收时刻 s', '前一消息时间戳 s', '下一消息时间戳 s'], [
    [runlink(r), edge, num(stats['largest_receipt_gaps'][0]['previous_receive_sim_s'])+' / '+num(stats['largest_receipt_gaps'][0]['next_receive_sim_s']),
     num(stats['largest_receipt_gaps'][0]['previous_stamp_sim_s']), num(stats['largest_receipt_gaps'][0]['next_stamp_sim_s'])]
    for r in diagnostic for edge, stats in r.get('tf_receipt_diagnostic', {}).items() if stats['largest_receipt_gaps']])
add('两个原始采样文件为 `tf_default_diag_01_tf_receipts.jsonl` 与 `tf_restamp_diag_01_tf_receipts.jsonl`。诊断运行增加订阅/回调负载，未混入六次正式运行的汇总。')
add()
add('## 5. B 记录器与定位误差')
add()
table(['运行', '记录器状态', '位姿行数', '全程地图位姿无效', '任务窗口无效/总行', '任务窗口无效率 %', '结构异常行', '记录器 TF 日志条数'], [
    [runlink(r), r['recorder']['status'], r['poses_rows'], r['poses_invalid'],
     f"{r['recorder']['mission_window']['map_invalid']}/{r['recorder']['mission_window']['rows']}",
     num(r['mission_pose_invalid_pct']), len(r['recorder']['malformed_rows']), len(r['recorder']['tf_log_events'])] for r in rows])
add('“结构正常”只表示 CSV 可解析、必需数值有限，map_valid=false 时地图坐标为空是 B 的设计；不表示每行均有有效地图位姿。B 的 trace_recorder.lookup 会捕获 TransformException 并返回 None，**不打印该异常**，因此日志零条不能证明零 TF 查询失败。应结合 invalid_reason、元数据计数与任务窗口有效率判断。')
add()
table(['运行', '全部无效原因及数量'], [[runlink(r), r['recorder']['all']['invalid_reasons']] for r in rows])
table(['运行', '任务启动前无效/总行', '任务结束后无效/总行'], [[runlink(r),
    f"{r['recorder']['before_mission']['map_invalid']}/{r['recorder']['before_mission']['rows']}",
    f"{r['recorder']['after_mission']['map_invalid']}/{r['recorder']['after_mission']['rows']}"] for r in rows])
add('定位误差：**未测量**。现有离线定位评估需要独立真值轨迹，本次没有采集运行时真值；不能用 B 的 odom/map 轨迹自比替代独立误差。有效记录率只能部分说明轨迹是否可用于评估，不能证明 restamp 不影响轨迹精度。')
add()
add('## 6. 失败、无效运行与保留情况')
add()
failures = [r for r in rows if r['needs_review'] or r['termination_reason'] != 'exploration_exhausted_incomplete' or not r['verified_stop']]
table(['运行', '实验有效性', '失败/终止说明'], [[runlink(r), '需复核/无效' if r['needs_review'] else '有效；纳入对应统计',
    r['termination_reason']+('; 未验证停稳' if not r['verified_stop'] else '; 已验证停稳')] for r in failures])
add('参数错误或启动无效才使用新 ID 补跑；条件相关的 TF/恢复失败不丢弃、不通过补跑替换。所有日志、地图、参数读回及失败结果均保留，未覆盖已有运行目录。关闭期若 Gazebo 报 -11，会在其他错误表中列出；应与任务运行中的故障分开看。')
add()
table(['运行', '进入恢复/达到上限的原因', 'Spin 终态与次数'], [[runlink(r),
    dict(Counter(e['reason'] for e in r.get('recovery_entries', []))), r['spin_results']]
    for r in rows if r['recoveries'] or any('status=6' in k for k in r['spin_results'])])
add('Spin 的失败没有专用核心事件，按原有超时进入恢复；因此 recovery_limit 不能自动归因于 TF，也不能只看 NavigateToPose 的 102 数量评判整体运行。')
add()
add('## 7. 结论、推测与局限性')
add()
add((root/'conclusions.md').read_text(encoding='utf-8').rstrip())
add()
add('共同限制：仅分支地图、每组 3 次；随机种子未受控；两项参数同时改变，无法分离各自作用；自主路线随失败而变化；诊断各只有一次且有观测负载；接收时间戳年龄不等于计算/网络延迟；未测独立定位误差。与旧仿真自带里程计的 18/18 结果不作直接归因比较。')
add()
add('## 8. 可转发给 B 的中文小结（不超过 8 行）')
add()
message = (root/'message_to_b.txt').read_text(encoding='utf-8').strip()
assert len(message.splitlines()) <= 8
add('```text\n'+message+'\n```')
add()
add('复核入口：[原始分析](analysis.json)、[每次指标 CSV](run_metrics.csv)、[版本和参数证据](provenance.json)、[最后完整性核对](final_integrity.json)。本次未修改 B/A、任务逻辑、mission 默认参数或工作日志；未提交、推送或联系队友。')
(root/'validation.md').write_text('\n'.join(out)+'\n', encoding='utf-8')
print('Wrote final validation.md with', len(rows), 'runs and', len(message.splitlines()), 'message lines.')
