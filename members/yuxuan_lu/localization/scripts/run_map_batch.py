#!/usr/bin/env python3
"""Run loop and blocked simulation checks sequentially; preserve every failure."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def stop(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=5)


def main():
    root = Path(__file__).resolve().parents[1]
    if not Path('/opt/ros/jazzy/setup.bash').exists():
        raise SystemExit('ROS 2 Jazzy is required. Run in Ubuntu or the GitHub workflow.')
    output = root/'results'/('batch_'+time.strftime('%Y%m%dT%H%M%SZ',time.gmtime())+'_'+str(os.getpid()))
    output.mkdir(parents=True, exist_ok=False)
    revision = subprocess.check_output(['git','rev-parse','HEAD'], cwd=root, text=True).strip()
    reports = []
    for index, scene in enumerate(('loop','blocked')):
        folder = output/scene; folder.mkdir()
        env = dict(os.environ, ROS_DOMAIN_ID=str(161+index), ROS_LOCALHOST_ONLY='1',
                   GZ_PARTITION='ir13_'+output.name+'_'+scene)
        report = {'scenario':scene, 'commit':revision, 'status':'failed'}
        command = ['bash','scripts/start_with_a.sh','scenario:='+scene,'navigation:=true',
                   'rviz:=false','record:=true','run_id:=telemetry','output_root:='+str(folder)]
        with (folder/'launch.log').open('w') as log:
            launch = subprocess.Popen(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe = None
            try:
                with (folder/'probe.log').open('w') as plog:
                    probe = subprocess.Popen([sys.executable,'scripts/map_runtime_probe.py','--output',str(folder)],
                        cwd=root, env=env, stdout=plog, stderr=subprocess.STDOUT, start_new_session=True)
                    code = probe.wait(timeout=600)
                if (folder/'probe.json').exists():
                    report.update(json.loads((folder/'probe.json').read_text()))
                else:
                    report['reason'] = 'probe exited without report: '+str(code)
                if code:
                    report['status'] = 'failed'
            except Exception as exc:
                report.update(status='failed', reason=str(exc))
            finally:
                if probe is not None: stop(probe)
                stop(launch)
        metadata = folder/'telemetry/metadata.json'
        if metadata.exists():
            meta = json.loads(metadata.read_text()); report['recorder_status'] = meta.get('status')
            if meta.get('status') != 'closed':
                report.update(status='failed', recorder_error='metadata not closed')
            poses = folder/'telemetry/poses.csv'
            if poses.exists():
                with poses.open() as f: rows = list(csv.DictReader(f))
                valid = sum(r['map_valid']=='True' for r in rows)
                report['pose_rows'] = len(rows)
                report['pose_map_valid_fraction'] = valid/len(rows) if rows else None
                if not rows or not valid:
                    report.update(status='failed', recorder_error='no valid map pose rows')
        else:
            report.update(status='failed', recorder_error='missing metadata')
        (folder/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        reports.append(report)
        print(scene+': '+report['status']+' — '+report.get('reason','see summary.json'),flush=True)
    (output/'summary.json').write_text(json.dumps(reports,indent=2)+'\n')
    print('Results: '+str(output),flush=True)
    return 0 if all(r['status']=='passed' for r in reports) else 1

if __name__ == '__main__':
    raise SystemExit(main())
