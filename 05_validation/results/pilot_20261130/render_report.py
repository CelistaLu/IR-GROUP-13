"""Render per-run pilot evidence side by side. Does not launch or modify missions."""
import argparse
import json
from pathlib import Path


BATCH = Path(__file__).resolve().parent
SMOKE = 'pilot_smoke_branch_baseline_01'
DASH = '—'


def read(path):
    return json.loads(path.read_bytes()) if path.is_file() else {}


def show(x):
    if x is None:
        return DASH
    if isinstance(x, bool):
        return '是' if x else '否'
    if isinstance(x, float):
        return f'{x:.3f}'.rstrip('0').rstrip('.')
    return str(x).replace('|', r'\|').replace('\n', ' ')


def joined(*values):
    return ' / '.join(show(v) for v in values)


def counts(mapping):
    if mapping is None:
        return DASH
    return '，'.join(f'{k} {show(v)}' for k, v in sorted(mapping.items())) or '0'


def distribution(stats):
    if not stats or stats.get('count') is None:
        return DASH
    if not stats['count']:
        return '无样本'
    return (f"n={stats['count']} · " +
            joined(*(stats.get(k) for k in ('min', 'q1', 'median', 'q3', 'max'))))


def table(headers, rows):
    def row(cells):
        return '| ' + ' | '.join(str(v) for v in cells) + ' |'
    return '\n'.join([row(headers), row(['---'] * len(headers)), *(row(r) for r in rows)])


def load_run(batch, run_id):
    runs = batch / 'runs'
    pre = read(runs / f'{run_id}_preflight.json')
    monitor = read(runs / f'{run_id}_monitor.json')
    folder = runs / run_id
    metric = read(batch / 'metrics' / f'{run_id}.json')
    truth = read(batch / 'truth' / f'{run_id}.json')
    result = read(folder / 'test_result.json')
    status = result.get('status') or metric.get('harness_status')
    if monitor.get('stop_reason'):
        state = '监测中止 · ' + monitor['stop_reason']
    elif status in ('passed', 'failed'):
        state = {'passed': '脚本通过', 'failed': '脚本失败'}[status]
    elif monitor:
        state = '已结束 · 脚本退出码 ' + show(monitor.get('runner_exit'))
    elif pre or folder.exists() or metric or truth:
        state = '已有资料，未见结束记录'
    else:
        state = '未见启动记录'
    evidence = []
    for text, path in [('逐次指标', batch/'metrics'/f'{run_id}.json'), ('离线真值', batch/'truth'/f'{run_id}.json'),
                       ('时钟与磁盘', runs/f'{run_id}_monitor.json'), ('运行结果', folder/'test_result.json')]:
        if path.is_file():
            evidence.append(f'[{text}]({path.relative_to(batch).as_posix()})')
    return dict(id=run_id, state=state, metric=metric, truth=truth, monitor=monitor,
                evidence=' · '.join(evidence) or DASH)


def class_totals(registered, required):
    if registered is None or required is None:
        return DASH
    return '，'.join(f'{k} {registered.get(k, 0)}/{v}' for k, v in sorted(required.items()))


def indicators(run):
    m, truth, monitor = run['metric'], run['truth'], run['monitor']
    mission = m.get('mission', {})
    p = m.get('perception', {})
    conf = m.get('confirmation', {})
    walls = m.get('walls', {})
    d = m.get('distance_to_frontier_m', {})
    low = d.get('after_hold_low_ticks', {})
    view = truth.get('signs_with_good_view') or {}
    wc = walls.get('wall_view_counts') or {}
    timing = walls.get('selection_timings_s') or {}
    required, got = mission.get('required_class_counts'), mission.get('registered_class_counts')
    attempted = conf.get('confirmed_by_attempt_entry')
    attempts = None
    if attempted is not None:
        attempts = {f"{v['class_label']}#{k}": v['count'] for k, v in attempted.items()}
    ids = mission.get('registered_ids')
    size = monitor.get('image_bytes', p.get('images_bytes'))
    observed = p.get('mapped_csv_present')
    has_detector = bool(p.get('publisher_log_files'))
    return {
        '运行状态': run['state'],
        '结束原因': show(mission.get('termination_reason')),
        '完成 / 已验证停稳': joined(mission.get('completed'), mission.get('verified_stop')),
        '仿真秒 / 路程 m': joined(mission.get('elapsed_sim_s'), mission.get('distance_m')),
        '登记数 / 各类登记数与要求数': joined(len(ids) if ids is not None else None, class_totals(got, required)),
        '恢复 / 扫描失败 / 导航 102': joined(mission.get('recoveries'), mission.get('sweeps_failed'), mission.get('nav_102')),
        'TF 外推日志行 / 时钟回跳次数': joined(mission.get('tf_extrapolation_log_lines'),
                                    monitor.get('clock_backward_steps', mission.get('clock_backward_steps'))),
        '检测发布总条数 / 分类': joined(p.get('published'), counts(p.get('published_by_class'))) if has_detector else DASH,
        '有发布的图像帧 / 同帧多块次数': joined(p.get('source_frames'), p.get('multi_sign_frames')) if has_detector else DASH,
        'B 开关启动日志 / 运行上下文': joined(p.get('b_start_logged_true'), p.get('b_run_context_class_only')),
        '映射有效 / 无效 / 空 ID': joined(p.get('mapped_valid'), p.get('mapped_invalid'),
                                      (p.get('mapped_id_counts') or {}).get('empty', 0)) if observed else DASH,
        '映射无效原因': counts(p.get('invalid_by_reason')) if observed else DASH,
        'C 触发 / 开始确认 / 确认成功': joined(conf.get('triggered'), conf.get('started'), conf.get('succeeded')),
        '空间匹配尝试条目及次数': counts(attempts),
        '达到 4 次上限的条目数': show(sum(bool(g['at_limit']) for g in attempted.values()) if attempted is not None else None),
        'images 文件数 / MiB': joined(monitor.get('images', p.get('images_files')), size/1024**2 if size is not None else None),
        '普通前沿导航段数': show(d.get('ordinary_navigation_segments')),
        '低 V 时距目标 m，全部 TICK': distribution(d.get('all_low_ticks')),
        '低 V 时距目标 m，满 5 s 后': distribution(low),
        '满 5 s 的低 V TICK，距目标 <2 m / ≥2 m': joined(low.get('below_guard'), low.get('at_or_beyond_guard')),
        '每段满 5 s 后首次低 V，距目标 m': distribution(d.get('first_low_after_hold_per_segment')),
        '墙面目标发出 / 到达 / 拒绝': joined(wc.get('issued'), wc.get('arrived'), wc.get('rejected')),
        '墙面目标拒绝原因': counts(walls.get('wall_view_rejection_reasons')),
        '墙面总长 / 已看 / 放弃 / 剩余 m': joined(*(walls.get(k) for k in
                                      ('wall_total_m', 'wall_seen_m', 'wall_abandoned_m', 'wall_remaining_m'))),
        '墙面选点计算耗时，墙钟 s': distribution(timing.get('compute_wall_s')),
        '墙面选点提交至返回，墙钟 s': distribution(timing.get('latency_wall_s')),
        '登记水平误差中位 / 最大 m': joined(truth.get('horizontal_error_median_m'), truth.get('horizontal_error_max_m')),
        '多个登记最近邻指向同一真值牌': ('、'.join(truth['duplicate_nearest_board_ids']) or '无')
                                  if 'duplicate_nearest_board_ids' in truth else DASH,
        '获得合格视角的牌数 / 场景牌数': joined(view.get('count'), view.get('of', truth.get('truth_board_count'))),
        '证据': run['evidence'],
    }


def comparison(runs, labels):
    values = [indicators(r) for r in runs]
    return table(['指标', *labels], [[key, *(v[key] for v in values)] for key in values[0]])


def proposed_table(runs, labels):
    rows = []
    for field, label in [
            ('proposed_alternatives_by_outcome', '替代计算结果'), ('proposed_alternatives_by_reason', '替代计算原因'),
            ('proposed_throttled', '节流总次数'), ('proposed_throttled_by_reason', '节流原因'),
            ('goal_switch_requests', '切换请求'), ('effective_goal_switches', '生效切换'),
            ('near_goal_discarded_results', 'near_goal 作废结果'),
            ('near_goal_policy_holds_reconstructed', '距目标 <2 m 时保持的策略调用（重建）'),
            ('low_gain_near_goal_policy_holds_reconstructed', '其中当前增益也低于阈值'),
            ('switched_goal_reselections', '旧目标被正常选点再次选中')]:
        cells = []
        for run in runs:
            value = run['metric'].get('proposed', {}).get(field)
            cells.append(counts(value) if isinstance(value, dict) else show(value))
        rows.append([label, *cells])
    return table(['Proposed 指标', *labels], rows)


def switch_details(runs):
    rows = []
    for run in runs:
        for s in run['metric'].get('proposed', {}).get('switches', []):
            old_again = s.get('later_old_reselections')
            arrived = s.get('new_goal_arrivals')
            rows.append([run['id'], show(s.get('at')), joined(s.get('old_id'), s.get('new_id')),
                         joined(s.get('current_gain_m2'), s.get('expected_gain_m2')),
                         joined(s.get('robot_to_old_at_request_m'), s.get('robot_to_old_at_ack_m')),
                         show(s.get('new_to_old_m')), show(bool(old_again) if old_again is not None else None),
                         show(bool(arrived) if arrived is not None else None)])
    if rows:
        return table(['运行', '生效时刻 s', '旧 / 新目标', 'V / 替代预期 m²', '请求 / 生效时机器人距旧目标 m',
                      '新旧目标间距 m', '旧目标后续重选', '新目标后续到达'], rows)
    return ''


def build_report(batch):
    smoke = load_run(batch, SMOKE)
    sections = ['# 连续检测 pilot 逐次结果',
                '同场景依次排列 Baseline 第一次、Proposed 第一次、Baseline 第二次、Proposed 第二次。'
                '各策略每场景计划两次，种子不受控。此前的运行使用旧检测器，数据口径不同。',
                '表中“—”表示缺少记录或该项不适用。距离与耗时分布按样本数、最小值、Q1、中位数、Q3、最大值列出。'
                'V 的门槛为 0.25 m²。尝试条目按类别与位置重建；每次尝试的时间和位置可在逐次指标中查看。'
                '离线位置误差取最近同类真值牌的水平距离；各登记点的匹配对象和误差、各真值牌最早达到合格视角的时间见离线真值文件。',
                '## 实验条件与复核',
                'W 使用 C 分支 `features/C_mission_planning` 的工作树（HEAD `b66dd8a`），保留已有 Proposed 和距离保护改动。'
                '本轮仅修改启动器，新增启动参数与空 ID 链路测试。A 的 `ea4a210` 由本机 git archive 导出。'
                'B 使用基于 `f688e69` 的既有本地开关。每次只启动一个连续检测器，C 用 class_position 关联。'
                '旧版 legacy 分支保留原来的三个按类检测器。真值评估在每次运行结束后读取其世界文件和记录。'
                ' [本轮源码差异](pilot_source.diff) · [备份](before/) · [本地排除规则差异](local_exclude.diff) · '
                '[A 文件哈希](a_live_continuous_sha256.json) · [B 及来源记录核对](source_preflight.json)',
                '四组单元测试从 267/270 变为 271/274。两次均只有原有 3 项布局测试缺少 W 外的模拟地图；新增 4 项全部通过。'
                '重建 g13_mission 前后安装审计均为 43/43 文件相符。'
                ' [改前测试](units_before.log) · [改后测试](units_after.log) · [重建](rebuild.log) · '
                '[安装改前](install_before.json) · [安装改后](install_after.json)',
                '各次独占 ROS 域并在运行前检查进程、对时服务与磁盘。step_watch 每约 20 ms 在 WSL 采样，'
                '将系统时钟相对单调时钟的负向跳变超过 50 ms 记为回跳。各次记录均包含关闭阶段。'
                '任务预算 600 仿真秒，汇总用时包含最终停稳，因此可能略超 600。共同测试夹具沿用原启动器的 Spin 上限。'
                ' [历史域核对](domain_history.json) · [冒烟门槛](smoke_gate.json) · [按次配置及关闭诊断](batch_audit.json)',
                '## 预备冒烟', comparison([smoke], ['branch · Baseline'])]
    for scene in ('branch', 'loop'):
        runs, labels = [], []
        for number in (1, 2):
            for policy, title in (('baseline', 'Baseline'), ('proposed', 'Proposed')):
                root_id = f'pilot_{scene}_{policy}_{number:02d}'
                run = load_run(batch, root_id)
                runs.append(run)
                labels.append(f'{title} {number}')
                retry = load_run(batch, root_id+'_retry')
                if retry['state'] != '未见启动记录':
                    runs.append(retry)
                    labels.append(f'{title} {number} 补跑')
        sections.extend([f'## {scene}',
                         table(['批次', '运行 ID', '运行状态'], [[label, r['id'], r['state']] for r, label in zip(runs, labels)])])
        if any(r['metric'] or r['monitor'] for r in runs):
            sections.append(comparison(runs, labels))
        tracked = [(r, name) for r, name in zip(runs, labels) if '_proposed_' in r['id']]
        if any(r['metric'].get('proposed') for r, _ in tracked):
            sections.append(proposed_table([r for r, _ in tracked], [name for _, name in tracked]))
            detail = switch_details([r for r, _ in tracked])
            if detail:
                sections.extend(['### 生效切换明细', detail])
    return '\n\n'.join(sections) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, default=BATCH)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    text = build_report(args.batch)
    if args.output:
        args.output.write_bytes(text.encode('utf-8'))
    else:
        print(text, end='')
