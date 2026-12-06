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
        return 'Yes' if x else 'No'
    if isinstance(x, float):
        return f'{x:.3f}'.rstrip('0').rstrip('.')
    return str(x).replace('|', r'\|').replace('\n', ' ')


def joined(*values):
    return ' / '.join(show(v) for v in values)


def counts(mapping):
    if mapping is None:
        return DASH
    return ', '.join(f'{k} {show(v)}' for k, v in sorted(mapping.items())) or '0'


def distribution(stats):
    if not stats or stats.get('count') is None:
        return DASH
    if not stats['count']:
        return 'No samples'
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
        state = 'Monitoring stopped · ' + monitor['stop_reason']
    elif status in ('passed', 'failed'):
        state = {'passed': 'Script passed', 'failed': 'Script failed'}[status]
    elif monitor:
        state = 'Ended · script exit code ' + show(monitor.get('runner_exit'))
    elif pre or folder.exists() or metric or truth:
        state = 'Records present, no end record seen'
    else:
        state = 'No launch record seen'
    evidence = []
    for text, path in [('Per-run metrics', batch/'metrics'/f'{run_id}.json'), ('Offline ground truth', batch/'truth'/f'{run_id}.json'),
                       ('Clock and disk', runs/f'{run_id}_monitor.json'), ('Run result', folder/'test_result.json')]:
        if path.is_file():
            evidence.append(f'[{text}]({path.relative_to(batch).as_posix()})')
    return dict(id=run_id, state=state, metric=metric, truth=truth, monitor=monitor,
                evidence=' · '.join(evidence) or DASH)


def class_totals(registered, required):
    if registered is None or required is None:
        return DASH
    return ', '.join(f'{k} {registered.get(k, 0)}/{v}' for k, v in sorted(required.items()))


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
        'Run status': run['state'],
        'End reason': show(mission.get('termination_reason')),
        'Completed / standstill verified': joined(mission.get('completed'), mission.get('verified_stop')),
        'Simulated s / distance m': joined(mission.get('elapsed_sim_s'), mission.get('distance_m')),
        'Registered / registered vs required per class': joined(len(ids) if ids is not None else None, class_totals(got, required)),
        'Recoveries / sweep failures / navigation 102': joined(mission.get('recoveries'), mission.get('sweeps_failed'), mission.get('nav_102')),
        'TF extrapolation log lines / clock jump-backs': joined(mission.get('tf_extrapolation_log_lines'),
                                    monitor.get('clock_backward_steps', mission.get('clock_backward_steps'))),
        'Total detections published / by class': joined(p.get('published'), counts(p.get('published_by_class'))) if has_detector else DASH,
        'Image frames with publications / multiple signs in one frame': joined(p.get('source_frames'), p.get('multi_sign_frames')) if has_detector else DASH,
        'B switch startup log / run context': joined(p.get('b_start_logged_true'), p.get('b_run_context_class_only')),
        'Mapping valid / invalid / empty ID': joined(p.get('mapped_valid'), p.get('mapped_invalid'),
                                      (p.get('mapped_id_counts') or {}).get('empty', 0)) if observed else DASH,
        'Reasons for invalid mapping': counts(p.get('invalid_by_reason')) if observed else DASH,
        'C triggers / confirmations started / confirmations succeeded': joined(conf.get('triggered'), conf.get('started'), conf.get('succeeded')),
        'Spatially matched attempt entries and counts': counts(attempts),
        'Entries reaching the cap of 4': show(sum(bool(g['at_limit']) for g in attempted.values()) if attempted is not None else None),
        'images files / MiB': joined(monitor.get('images', p.get('images_files')), size/1024**2 if size is not None else None),
        'Ordinary frontier navigation legs': show(d.get('ordinary_navigation_segments')),
        'Distance to goal at low V, m, all TICKs': distribution(d.get('all_low_ticks')),
        'Distance to goal at low V, m, after 5 s': distribution(low),
        'Low-V TICKs after 5 s, <2 m / ≥2 m from goal': joined(low.get('below_guard'), low.get('at_or_beyond_guard')),
        'First low V per leg after 5 s, distance to goal m': distribution(d.get('first_low_after_hold_per_segment')),
        'Wall goals sent / arrived / rejected': joined(wc.get('issued'), wc.get('arrived'), wc.get('rejected')),
        'Wall goal rejection reasons': counts(walls.get('wall_view_rejection_reasons')),
        'Wall total / seen / abandoned / remaining m': joined(*(walls.get(k) for k in
                                      ('wall_total_m', 'wall_seen_m', 'wall_abandoned_m', 'wall_remaining_m'))),
        'Wall selection computation time, wall-clock s': distribution(timing.get('compute_wall_s')),
        'Wall selection submit to return, wall-clock s': distribution(timing.get('latency_wall_s')),
        'Registration horizontal error median / max m': joined(truth.get('horizontal_error_median_m'), truth.get('horizontal_error_max_m')),
        'Several registrations nearest to the same ground-truth sign': (', '.join(truth['duplicate_nearest_board_ids']) or 'None')
                                  if 'duplicate_nearest_board_ids' in truth else DASH,
        'Signs with a valid view / signs in scene': joined(view.get('count'), view.get('of', truth.get('truth_board_count'))),
        'Evidence': run['evidence'],
    }


def comparison(runs, labels):
    values = [indicators(r) for r in runs]
    return table(['Metric', *labels], [[key, *(v[key] for v in values)] for key in values[0]])


def proposed_table(runs, labels):
    rows = []
    for field, label in [
            ('proposed_alternatives_by_outcome', 'Alternative computation results'), ('proposed_alternatives_by_reason', 'Alternative computation reasons'),
            ('proposed_throttled', 'Total throttles'), ('proposed_throttled_by_reason', 'Throttle reasons'),
            ('goal_switch_requests', 'Switch requests'), ('effective_goal_switches', 'Effective switches'),
            ('near_goal_discarded_results', 'Results discarded as near_goal'),
            ('near_goal_policy_holds_reconstructed', 'Strategy calls held because <2 m from goal (reconstructed)'),
            ('low_gain_near_goal_policy_holds_reconstructed', 'Of which the current gain was also below the threshold'),
            ('switched_goal_reselections', 'Old goal selected again by normal point selection')]:
        cells = []
        for run in runs:
            value = run['metric'].get('proposed', {}).get(field)
            cells.append(counts(value) if isinstance(value, dict) else show(value))
        rows.append([label, *cells])
    return table(['Proposed metric', *labels], rows)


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
        return table(['Run', 'Effective time s', 'Old / new goal', 'V / alternative expected m²', 'Robot distance to old goal at request / effect m',
                      'Distance between old and new goals m', 'Old goal reselected later', 'New goal reached later'], rows)
    return ''


def build_report(batch):
    smoke = load_run(batch, SMOKE)
    sections = ['# Per-run results of the continuous-detection pilot',
                'Within each scene the runs are listed in the order Baseline first, Proposed first, Baseline second, Proposed second. Each strategy is planned twice per scene, with seeds not controlled. Earlier runs used the old detector, so their data are measured differently.',
                'In the tables, "—" means a missing record or not applicable. Distance and time distributions are listed as sample count, minimum, Q1, median, Q3, maximum. The V threshold is 0.25 m². Attempt entries are reconstructed by class and position; the time and position of each attempt are in the per-run metrics. The offline position error is the horizontal distance to the nearest ground-truth sign of the same class; the matched sign and error of each registration point, and the earliest time each ground-truth sign got a valid view, are in the offline ground-truth files.',
                '## Experimental conditions and checks',
                "W uses the worktree of the C branch `features/C_mission_planning` (HEAD `b66dd8a`), keeping the existing Proposed and distance-guard changes. This round only modified the launcher, adding launch parameters and an empty-ID link test. A's `ea4a210` was exported with a local git archive. B uses the existing local switch based on `f688e69`. Only one continuous detector is launched each time, and C associates by class_position. The old legacy branch keeps the original three per-class detectors. Ground-truth evaluation reads each run's world file and records after the run ends. [This round's source diff](pilot_source.diff) · [backup](before/) · [local exclude rule diff](local_exclude.diff) · [A file hashes](a_live_continuous_sha256.json) · [B and provenance record check](source_preflight.json)",
                'The four unit test groups went from 267/270 to 271/274. In both cases only the 3 existing layout tests lacked the simulated maps outside W; all 4 new tests passed. The install audit before and after rebuilding g13_mission was 43/43 files matching both times. [Tests before](units_before.log) · [tests after](units_after.log) · [rebuild](rebuild.log) · [install before](install_before.json) · [install after](install_after.json)',
                "Each run had its own ROS domain, and processes, the time sync service and disk were checked before running. step_watch samples in WSL about every 20 ms, recording a negative jump of the system clock relative to the monotonic clock of more than 50 ms as a jump-back. Each record includes the shutdown phase. The mission budget is 600 simulated seconds; the summarised time includes the final standstill and may therefore slightly exceed 600. The shared test fixture keeps the original launcher's Spin limit. [Historical domain check](domain_history.json) · [smoke gate](smoke_gate.json) · [per-run configuration and shutdown diagnostics](batch_audit.json)",
                '## Preliminary smoke test', comparison([smoke], ['branch · Baseline'])]
    for scene in ('branch', 'loop'):
        runs, labels = [], []
        for number in (1, 2):
            for policy, title in (('baseline', 'Baseline'), ('proposed', 'Proposed')):
                root_id = f'pilot_{scene}_{policy}_{number:02d}'
                run = load_run(batch, root_id)
                runs.append(run)
                labels.append(f'{title} {number}')
                retry = load_run(batch, root_id+'_retry')
                if retry['state'] != 'No launch record seen':
                    runs.append(retry)
                    labels.append(f'{title} {number} retry')
        sections.extend([f'## {scene}',
                         table(['Batch', 'Run ID', 'Run status'], [[label, r['id'], r['state']] for r, label in zip(runs, labels)])])
        if any(r['metric'] or r['monitor'] for r in runs):
            sections.append(comparison(runs, labels))
        tracked = [(r, name) for r, name in zip(runs, labels) if '_proposed_' in r['id']]
        if any(r['metric'].get('proposed') for r, _ in tracked):
            sections.append(proposed_table([r for r, _ in tracked], [name for _, name in tracked]))
            detail = switch_details([r for r, _ in tracked])
            if detail:
                sections.extend(['### Details of effective switches', detail])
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
