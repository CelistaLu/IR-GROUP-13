"""Evaluation-only Gazebo recorder. Explorer never reads this file."""
import json
import subprocess
import sys

process=subprocess.Popen(['gz','topic','-e','-t','/world/default/dynamic_pose/info',
                          '--json-output','-d',sys.argv[2]],stdout=subprocess.PIPE,text=True)
last=-1
try:
    with open(sys.argv[1],'w') as output:
        for line in process.stdout:
            try:
                message=json.loads(line)
                stamp=message['header']['stamp']; t=float(stamp.get('sec',0))+float(stamp.get('nsec',0))/1e9
                if t-last < .25: continue
                robot=next(p for p in message['pose'] if p.get('name')=='turtlebot3_waffle')
                output.write(json.dumps({'sim_time_s':t,**robot['position']})+'\n'); output.flush(); last=t
            except (ValueError,KeyError,StopIteration): continue
finally:
    process.terminate(); process.wait(timeout=5)
