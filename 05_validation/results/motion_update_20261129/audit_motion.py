"""Join actual motion action intervals, command samples and independent B wheel odometry."""
import argparse
import csv
import json
import math
from pathlib import Path


def rows(path):
    return [json.loads(s) for s in path.read_text(encoding='utf-8').splitlines() if s]


def read_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def evaluate(result, logs):
    run = result.name
    ops = rows(result / 'nav_goals.jsonl')
    transitions = rows(result / 'transitions.jsonl')
    odom = read_csv(logs / 'b_telemetry' / run / 'poses.csv')
    cmds = read_csv(logs / 'motion_samples.csv')
    terminal = {r['token']: r for r in ops if r['event'] == 'finished'}
    motions = []
    for op in ops:
        if op['event'] != 'sent' or op['kind'] == 'nav':
            continue
        end = terminal.get(op['token'])
        if not end:
            motions.append(dict(token=op['token'], outcome='no_terminal_receipt'))
            continue
        start, stop = op['at'], end['at']
        command = [abs(float(c['angular_z_rad_s'])) for c in cmds if start <= float(c['sim_s']) <= stop]
        wheel = [(float(r['stamp']), float(r['angular'])) for r in odom if start <= float(r['stamp']) <= stop]
        angle = sum((tb-ta)*(a+b)/2 for (ta,a),(tb,b) in zip(wheel,wheel[1:]))
        motions.append(dict(token=op['token'], kind=op['kind'], start=start, stop=stop,
                            goal=op['goal'], requested_rad=op['target_yaw'], status=end['status'],
                            error=end['error'], cancelled=end['cancel_requested'], wheel_angle_rad=angle,
                            cmd_samples=len(command), cmd_max_abs=max(command, default=None),
                            odom_samples=len(wheel), odom_max_abs=max((abs(v) for _,v in wheel), default=None)))
    start_sweeps = [m for m in motions if m.get('kind') == 'spin' and m.get('goal') is None]
    confirm = [r for r in ops if r['event'] == 'confirmation_started']
    first_action = next((r for r in ops if r['event'] == 'sent'), {})
    return dict(summary=json.loads((result / 'summary.json').read_text()), motion_intervals=motions,
                startup_was_first=first_action.get('kind') == 'spin' and first_action.get('goal') is None,
                startup_sweeps=start_sweeps,
                full_startup_sweeps=sum(s['status']==4 and not s['cancelled'] and
                                        abs(s['wheel_angle_rad'] - 2*math.pi) < math.radians(10) for s in start_sweeps),
                cmd_tolerance_rad_s=1e-5, odom_tolerance_rad_s=.05,
                sweep_timeouts=[r for r in transitions if r['reason'] == 'sweep_timeout_reselect'],
                spin_server_timeouts=[r for r in terminal.values() if r['kind']=='spin' and r['error']==702],
                nav_102=[r for r in terminal.values() if r['kind'] == 'nav' and r['error'] == 102],
                confirmations=confirm,
                alignment_degrees=[r['alignment_error_deg'] for r in confirm
                    if r['mode'] != 'retry' and (r.get('preceding_turn') or {}).get('outcome') == 'success'],
                retry_degrees=[r['alignment_error_deg'] for r in confirm if r['mode'] == 'retry'],
                active_revisits=[r for r in rows(result/'adapter.jsonl') if r.get('event','').startswith('revisit')])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run')
    parser.add_argument('log_root', type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    audit = evaluate(here.parents[2] / 'results' / args.run, args.log_root / args.run)
    with (here / f'{args.run}_motion.json').open('x', encoding='utf-8') as out:
        json.dump(audit, out, indent=2)
