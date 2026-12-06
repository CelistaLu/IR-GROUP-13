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
    return 'not measured' if value is None else f'{value:.{digits}f}'
def span(stats, digits=3):
    return 'not measured' if not stats.get('n') else f"{num(stats['median'], digits)} [{num(stats['min'], digits)}, {num(stats['max'], digits)}]"
def runlink(r):
    return f"[{r['run_id']}]({r['run_id']}/experiment_check.json)"

add('# Branch map: SLAM parameters versus navigation TF failures')
add()
add('Date: 2026-11-26 (Europe/London). This experiment is a descriptive pilot under the same B wheel odometry chain; each group has 3 formal runs plus 1 diagnostic run each. Random seeds are not controlled, and no statistical significance test is performed.')
add()
add('## 1. Experimental conditions, versions and rebuild check')
add()
add('Only `g13_mission` was rebuilt, through `scripts/rebuild.sh`. The 36 installed source/data files match the source files one by one by SHA256, with no extra installed Python files. The four test groups gave **60 + 41 + 16 + 42 = 159 passed, 0 failed, 0 skipped**, and the simulation was started only after all passed. See the [build log](build.log), [per-file install check](installed_files.json) and [test results](unit_suites.json).')
add()
add('B uses the existing 11-24 workspace `f688e69248e4e1028f13c06395b59ae8b329467d`; the simulation uses A\'s `members/sheng_lin/simulation` assets inside that snapshot. The A vision copy version is `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`; there was no detection this time and the vision nodes were not started. C is the local 11-26 source "create instances only after confirmation", with per-file hashes in [provenance.json](provenance.json); no commit was created.')
add()
add('Fixed conditions: branch, Baseline, trust_id, the original `config/mission.yaml` defaults, B wheel odometry, headless. Each run had its own ROS domain, alternating default/restamp; both conditions pass `--slam-params-file` explicitly. The original run script only gained `--log-root`, with the default directory unchanged; see the [script diff](run_live_test.diff). The diagnostic subscriber was started only in the extra diagnostic runs.')
add()
table(['Condition', 'File', 'restamp_tf', 'transform_timeout', 'SHA256'], [
    ['default', '[Verbatim copy](inputs/slam_b_default.yaml)', 'Not declared in file; read back false', '0.2', provenance['slam_files']['slam_b_default.yaml']['sha256']],
    ['restamp', '[Two overrides](inputs/slam_restamp.yaml)', 'true', '2.0', provenance['slam_files']['slam_restamp.yaml']['sha256']]])
add('The full difference between the two files is below; a semantic YAML comparison confirmed that only these two items differ. map_update_interval=1.0, minimum_time_interval=0.1, transform_publish_period=0.02 and others are unchanged.')
add()
add('```diff\n'+(root/'slam_params.diff').read_text().rstrip()+'\n```')
add()
table(['Order', 'Run', 'Purpose', 'Actual restamp_tf', 'Actual timeout', 'Parameters valid'], [
    [i, runlink(r), 'Diagnostic, not in summary' if r['diagnostic'] else 'Formal',
     str(r['actual_parameters'].get('restamp_tf')).lower(), r['actual_parameters'].get('transform_timeout'),
     'Yes' if r['valid_parameters'] and r.get('slam_hash_matches_b') else 'No'] for i, r in enumerate(rows, 1)])
add("Each run's raw parameter read-back file is `selected_actual_params.json` in the corresponding log directory. The SLAM hash in C's `run_context.json` was checked against B's recorder metadata run by run; commands and order are in [run_order.jsonl](run_order.jsonl).")
add()
add("B's metadata hashes of the world, navigation parameters, localization parameters and manifest are consistent across runs. The raw hash of the generated robot SDF includes each run's temporary file path and therefore differs; the [offline replay check](robot_hash_replay/result.json) and [diff](robot_hash_replay/generated_robot.diff) verify that the same input expanded in different directories changes only xacro comments, and the XML without comments is identical. No A/B source files were changed.")
add()
add('## 2. Per-run results and formal run summary')
add()
add("All times are simulated seconds from mission start to result saving; distance is B's cumulative wheel odometry. Successes/aborts/active cancellations are counted by NavigateToPose terminal state; rotation sweeps are not counted as navigation goals. `102` is a subset of aborts; active cancellations are not mixed into the error abort rate.")
add()
table(['Run', 'End reason', 'Standstill verified', 'Time s', 'Distance m', 'Sent', 'Succeeded', 'Aborted (error codes)', 'Actively cancelled', 'Recoveries'], [
    [runlink(r), r['termination_reason'], 'Yes' if r['verified_stop'] else 'No', num(r['elapsed_sim_s']), num(r['distance_m']),
     r['goals_sent'], r['goals_succeeded'], f"{r['goals_aborted']} ({r['aborted_by_error'] or 'none'})", r['goals_cancelled'], r['recoveries']] for r in rows])
add("`exploration_exhausted_incomplete` is the expected termination of exploration without detection; `recovery_limit` is an actual mission failure and is still included as a valid experimental result. C's raw output is kept in `C_Exploration_Mission/results/<run_id>/`.")
add()
table(['Run', 'Indoor known cells %', 'Reachable centre %', 'future log lines', 'past log lines', 'data too old lines'], [
    [runlink(r), num(r.get('interior_known_pct')), num(r.get('reachable_known_pct')), r['tf_future'], r['tf_past'], r['tf_data_too_old']] for r in rows])
add("Coverage reuses `03_src/frontiers/evaluate_coverage.py`, exactly as for 11-24's `c_branch_b_default_06`: 0.05 m reference grid, reachable centre at least 0.23 m from walls, fixed spawn-point coordinate alignment; wall geometry is read only after the run ends. Each run's `final_coverage.json/png` and `coverage_evaluation.log` are saved.")
add()
labels = {'elapsed_sim_s':'Simulated time s', 'distance_m':'Distance m', 'goals_sent':'Goals sent',
    'goals_succeeded':'Goals succeeded', 'goals_aborted':'Goals aborted', 'goals_tf102':'102 aborts', 'goals_cancelled':'Active cancellations',
    'tf_future':'future log lines', 'tf_past':'past log lines', 'tf_data_too_old':'data too old lines',
    'interior_known_pct':'Indoor known cells %', 'reachable_known_pct':'Reachable centre %', 'poses_rows':'B total pose rows',
    'poses_invalid':'B total invalid map pose rows', 'mission_pose_invalid_pct':'Invalid map pose rate in mission window %', 'recoveries':'Recoveries'}
add('**Median [minimum, maximum]** of the formal runs (n=3 per group; diagnostic runs excluded):')
add()
table(['Metric', 'default', 'restamp'], [[label]+[span(data['formal_summary'][condition]['metrics'][key])
    for condition in ['default', 'restamp']] for key, label in labels.items()])
table(['Condition', 'Formal runs', 'Sent/succeeded/aborted/actively cancelled', '102 / terminal goals not actively cancelled'], [
    [condition, data['formal_summary'][condition]['n'],
     '/'.join(str(data['formal_summary'][condition]['pooled'][key]) for key in ['goals_sent','goals_succeeded','goals_aborted','goals_cancelled']),
     str(data['formal_summary'][condition]['pooled']['goals_tf102'])+'/'+str(
         data['formal_summary'][condition]['pooled']['goals_succeeded']+data['formal_summary'][condition]['pooled']['goals_aborted'])]
    for condition in ['default', 'restamp']])
add('Goals within one run are not independent samples, and routes also change because of failures/recoveries; the summarised goal ratios only describe these runs and are not used as a statistical test.')
add()
add('## 3. TF logs: counts by node and direction, and per-occurrence time differences')
add()
add('The counts below are raw log lines; follow-up messages such as "unable to transform goal pose" are not counted again as a 102 abort. Startup waits may also print `tf error` at INFO level; these are kept and marked with their phase in the details, so the past total does not equal the number of navigation failures during the mission.')
add()
node_types = sorted({key for r in rows for key in r['tf_counts_by_node_type']})
table(['Node:type', 'default formal total', 'restamp formal total', 'default diagnostic', 'restamp diagnostic'], [
    [key]+[sum(r['tf_counts_by_node_type'].get(key, 0) for r in rows if r['condition']==condition and r['diagnostic']==diag)
           for diag, condition in [(False,'default'),(False,'restamp'),(True,'default'),(True,'restamp')]] for key in node_types])
lag_rows = []
for r in rows:
    for event in r['tf_events']:
        if 'lag_ms' not in event:
            continue
        t = event['requested_sim_s']
        phase = 'Before start' if t < r['summary']['start_sim_time'] else ('During mission' if t <= r['summary']['end_sim_time'] else 'After mission')
        lag_rows.append([f"[{r['run_id']}:{event['line']}]({r['run_id']}/launch.log)", event['node'],
            event['type']+'/'+event['severity'], phase, num(t,6), num(event['available_sim_s'],6),
            num(event['lag_ms']), ' → '.join(event.get('lookup_frames', [])) or 'See adjacent raw log lines'])
table(['Run:line', 'Node', 'Direction/level', 'Phase', 'Request time s', 'Latest/earliest TF s', 'Time difference ms', 'Queried frames'], lag_rows)
add('For future, the difference is request time − latest TF; for past, earliest TF − request time; for age_detail, Data time − Transform time. These differences are the missing time coverage of the query, not independently measured network transport delays.')
add()
add('Other ERROR/FATAL types and behavioural-failure WARNs (including Spin collision warnings, follow-up output after navigation failures and shutdown-phase process errors) are listed below; the full line-by-line content is in [analysis.json](analysis.json).')
add()
other_keys = sorted({key for r in rows for key in r['other_errors_grouped']})
table(['Node and normalised message', 'default formal', 'restamp formal', 'Diagnostic total'], [[key]+[
    sum(r['other_errors_grouped'].get(key,0) for r in rows if r['condition']==condition and not r['diagnostic'])
    for condition in ['default','restamp']]+[sum(r['other_errors_grouped'].get(key,0) for r in diagnostic)] for key in other_keys])
filter_keys = sorted({key for r in rows for key in r['filter_counts']})
table(['TF message filter information', 'default formal', 'restamp formal', 'Diagnostic total'], [[key]+[
    sum(r['filter_counts'].get(key,0) for r in rows if r['condition']==condition and not r['diagnostic'])
    for condition in ['default','restamp']]+[sum(r['filter_counts'].get(key,0) for r in diagnostic)] for key in filter_keys])
add('Filter queue_full / before_cache messages are counted separately from explicit TF extrapolation exceptions and cannot be equated one by one with navigation failures.')
add()
add('## 4. Two separate diagnostics: difference between receive time and timestamp for each TF link')
add()
add("The diagnostic script [tf_receipt_probe.py](tools/tf_receipt_probe.py) only passively subscribes to dynamic `/tf` (and the ROS simulation clock `/clock`); it does not query TF, publish control or read ground truth. The receive time is the ROS simulation time inside the probe callback, with each raw value kept. To exclude the startup/shutdown phases, the table below uses the window from C's mission start_sim_time to end_sim_time; full startup-period statistics are saved separately in analysis.json.")
add()
add("Definition: **signed timestamp age = simulation time on receipt − TF timestamp**. A negative value means the TF carries a future timestamp; it cannot be interpreted as negative network delay or higher localization accuracy; the probe's own scheduling also affects this measurement.")
add()
diag_rows = []
for r in diagnostic:
    for edge, stats in r.get('tf_receipt_diagnostic', {}).items():
        values = stats['mission_window_ms']
        diag_rows.append([runlink(r), edge, values['n'], num(values.get('mean')), num(values.get('max')),
            num(values.get('min')), num(values.get('median')), num(values.get('p95')), values.get('positive_age_count'), values.get('future_dated_count')])
table(['Run', 'TF link', 'Samples', 'Mean ms', 'Max ms', 'Min ms', 'Median ms', 'P95 ms', 'Positive-age samples', 'Future-stamp samples'], diag_rows)
add('The maximum interval between adjacent TF receive callbacks is also listed, to avoid misreading "small age on receipt" as publishing/receiving always being continuous; the monotonic wall clock is used only for probe diagnostics and is not part of the mission budget.')
add()
table(['Diagnostic run', 'TF link', 'Max simulated receive interval ms', 'Max wall-clock receive interval ms'], [
    [runlink(r), edge, num(stats['sim_receipt_gap_ms'].get('max')), num(stats['wall_receipt_gap_ms'].get('max'))]
    for r in diagnostic for edge, stats in r.get('tf_receipt_diagnostic', {}).items()])
table(['Diagnostic run', 'TF link', 'Receive times before/after the longest interval s', 'Previous message timestamp s', 'Next message timestamp s'], [
    [runlink(r), edge, num(stats['largest_receipt_gaps'][0]['previous_receive_sim_s'])+' / '+num(stats['largest_receipt_gaps'][0]['next_receive_sim_s']),
     num(stats['largest_receipt_gaps'][0]['previous_stamp_sim_s']), num(stats['largest_receipt_gaps'][0]['next_stamp_sim_s'])]
    for r in diagnostic for edge, stats in r.get('tf_receipt_diagnostic', {}).items() if stats['largest_receipt_gaps']])
add('The two raw sample files are `tf_default_diag_01_tf_receipts.jsonl` and `tf_restamp_diag_01_tf_receipts.jsonl`. The diagnostic runs add subscription/callback load and are not mixed into the summary of the six formal runs.')
add()
add('## 5. B recorder and localization error')
add()
table(['Run', 'Recorder state', 'Pose rows', 'Invalid map poses over the whole run', 'Invalid/total rows in mission window', 'Invalid rate in mission window %', 'Structurally abnormal rows', 'Recorder TF log lines'], [
    [runlink(r), r['recorder']['status'], r['poses_rows'], r['poses_invalid'],
     f"{r['recorder']['mission_window']['map_invalid']}/{r['recorder']['mission_window']['rows']}",
     num(r['mission_pose_invalid_pct']), len(r['recorder']['malformed_rows']), len(r['recorder']['tf_log_events'])] for r in rows])
add('"Structurally normal" only means the CSV parses and the required values are finite; empty map coordinates when map_valid=false are B\'s design. It does not mean every row has a valid map pose. B\'s trace_recorder.lookup catches TransformException and returns None, **without printing the exception**, so zero log lines cannot prove zero TF query failures. Judge by invalid_reason, metadata counts and the valid rate in the mission window together.')
add()
table(['Run', 'All invalid reasons and counts'], [[runlink(r), r['recorder']['all']['invalid_reasons']] for r in rows])
table(['Run', 'Invalid/total rows before mission start', 'Invalid/total rows after mission end'], [[runlink(r),
    f"{r['recorder']['before_mission']['map_invalid']}/{r['recorder']['before_mission']['rows']}",
    f"{r['recorder']['after_mission']['map_invalid']}/{r['recorder']['after_mission']['rows']}"] for r in rows])
add("Localization error: **not measured**. The existing offline localization evaluation needs an independent ground-truth trajectory, and no run-time ground truth was collected this time; comparing B's odom/map trajectories against each other cannot replace an independent error. The valid record rate only partly shows whether the trajectories can be used for evaluation, and cannot prove that restamp does not affect trajectory accuracy.")
add()
add('## 6. Failures, invalid runs and what was kept')
add()
failures = [r for r in rows if r['needs_review'] or r['termination_reason'] != 'exploration_exhausted_incomplete' or not r['verified_stop']]
table(['Run', 'Experimental validity', 'Failure/termination notes'], [[runlink(r), 'Needs review/invalid' if r['needs_review'] else 'Valid; included in the corresponding statistics',
    r['termination_reason']+('; standstill not verified' if not r['verified_stop'] else '; standstill verified')] for r in failures])
add('Only parameter errors or invalid launches are rerun under a new ID; condition-related TF/recovery failures are not discarded or replaced by reruns. All logs, maps, parameter read-backs and failure results are kept, and existing run directories were not overwritten. If Gazebo reports -11 during shutdown, it is listed in the other-errors table and should be viewed separately from faults during the mission.')
add()
table(['Run', 'Reason for entering recovery/reaching the limit', 'Spin terminal states and counts'], [[runlink(r),
    dict(Counter(e['reason'] for e in r.get('recovery_entries', []))), r['spin_results']]
    for r in rows if r['recoveries'] or any('status=6' in k for k in r['spin_results'])])
add('Spin failures have no dedicated core event and enter recovery through the existing timeout; therefore recovery_limit cannot be attributed automatically to TF, and the overall run cannot be judged only by the number of NavigateToPose 102 errors.')
add()
add('## 7. Conclusions, inferences and limitations')
add()
add((root/'conclusions.md').read_text(encoding='utf-8').rstrip())
add()
add("Shared limitations: branch map only, 3 runs per group; random seeds not controlled; two parameters changed at once, so their individual effects cannot be separated; autonomous routes change with failures; only one diagnostic run each, with observation load; timestamp age on receipt does not equal computation/network delay; independent localization error not measured. No direct causal comparison is made with the 18/18 result using the simulation's built-in odometry.")
add()
add('## 8. Short summary that can be forwarded to B (at most 8 lines)')
add()
message = (root/'message_to_b.txt').read_text(encoding='utf-8').strip()
assert len(message.splitlines()) <= 8
add('```text\n'+message+'\n```')
add()
add('Re-checking entry points: [raw analysis](analysis.json), [per-run metrics CSV](run_metrics.csv), [version and parameter evidence](provenance.json), [final integrity check](final_integrity.json). This round did not modify B/A, mission logic, mission default parameters or the work log; nothing was committed, pushed, or sent to teammates.')
(root/'validation.md').write_text('\n'.join(out)+'\n', encoding='utf-8')
print('Wrote final validation.md with', len(rows), 'runs and', len(message.splitlines()), 'message lines.')
