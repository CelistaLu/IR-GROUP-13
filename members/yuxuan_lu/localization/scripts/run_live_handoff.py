#!/usr/bin/env python3
"""Run a pinned A node with B in an isolated single-board Gazebo fixture.

Fixture ID is configured manually for this test. This is not autonomous identity,
original-map acceptance, or a C confirmation test.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
import yaml


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=25)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--a-simulation', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    a = args.a_simulation.resolve()
    if not (a/'vision/sign_detection_node.py').is_file():
        raise SystemExit('Pinned A live node missing')
    env = dict(os.environ, ROS_DOMAIN_ID='173', ROS_LOCALHOST_ONLY='1',
               GZ_PARTITION='b_live_'+str(os.getpid()))
    report = {'status':'failed', 'scope':'isolated single-board live A-to-B handoff',
              'b_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
              'a_commit':'6306b80a61f9e86d7f803a6d7b9be2dfcb774863',
              'identity':'manually configured sign_exit; not inferred or counted',
              'not_tested':['C confirmation','same-class instance association','original-map mission','navigation']}
    launch = detector = probe = None
    with tempfile.TemporaryDirectory(prefix='b_live_fixture_') as temp:
        sim = Path(temp)/'simulation'
        shutil.copytree(root/'../../sheng_lin/simulation', sim)
        world = sim/'config/underground_branch_signs.sdf.xacro'
        tree = ET.parse(world)
        w = tree.getroot().find('world')
        # Controlled test placement only; runtime perception/mapper never read truth.
        for model in list(w.findall('model')):
            if model.attrib.get('name') in ('sign_valve','sign_electric'):
                w.remove(model)
        board = w.find("model[@name='sign_exit']")
        board.find('pose').text = '-0.8 0.12 0.34 0 0 '+str(math.pi+0.45)
        ET.register_namespace('xacro','http://www.ros.org/wiki/xacro')
        tree.write(world,encoding='utf-8',xml_declaration=True)
        report['fixture'] = {'base_world':'branch','changed_exit_pose':[-0.8,0.12,0.34,0,0,math.pi+0.45],
                             'removed_signs':['sign_valve','sign_electric'],
                             'reason':'single known board, sufficiently oblique planar pose; not task performance evidence'}
        (output/'fixture_world.xacro').write_bytes(world.read_bytes())
        command = ['bash','scripts/start_with_a.sh','scenario:=branch','navigation:=false','rviz:=false',
                   'record:=true','run_id:=live_single_board','output_root:='+str(output/'telemetry'),
                   'simulation_dir:='+str(sim)]
        detector_command = [sys.executable,str(a/'vision/sign_detection_node.py'),'--ros-args',
                            '-p','use_sim_time:=true','-p','target_id:=sign_exit',
                            '-p','expected_class:=EXIT','-p','evidence_dir:='+str(output/'images')]
        report['launch_command'] = command
        report['detector_command'] = detector_command
        (output/'run_context.json').write_text(json.dumps(report,indent=2)+'\n')
        with (output/'launch.log').open('w') as log, (output/'detector.log').open('w') as dlog, (output/'probe.log').open('w') as plog:
            try:
                launch = subprocess.Popen(command,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                detector = subprocess.Popen(detector_command,cwd=a,env=env,stdout=dlog,stderr=subprocess.STDOUT,start_new_session=True)
                probe = subprocess.Popen([sys.executable,'scripts/live_handoff_probe.py','--output',str(output),
                                          '--evidence-dir',str(output/'images')],cwd=root,env=env,
                                         stdout=plog,stderr=subprocess.STDOUT,start_new_session=True)
                code = probe.wait(timeout=240)
                if (output/'probe.json').exists():
                    report['probe'] = json.loads((output/'probe.json').read_text())
                report['status'] = 'passed' if code == 0 else 'failed'
                report['probe_exit'] = code
                report['detector_exit_before_cleanup'] = detector.poll()
            except Exception as exc:
                report['reason'] = str(exc)
            finally:
                stop(probe)
                stop(detector)
                stop(launch)
        metadata = output/'telemetry/live_single_board/metadata.json'
        report['recorder_status'] = json.loads(metadata.read_text()).get('status') if metadata.exists() else 'missing'
        if report['recorder_status'] != 'closed':
            report['status'] = 'failed'
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    return 0 if report['status'] == 'passed' else 1

if __name__ == '__main__':
    raise SystemExit(main())
