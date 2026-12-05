"""Score a new mission against the same fixed truth as the paper."""
from reproduce import ROOT, rows, js, score_targets
from pathlib import Path
import json, zipfile, argparse
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('folder',type=Path,help='mission result directory')
args=parser.parse_args()
s=js(args.folder/'summary.json')
scene=s['scene']
targets=rows(args.folder/'targets.csv')
prefix='reference/reproduce_scores/'
with zipfile.ZipFile(ROOT/'evidence/formal.zip') as z:
    truth=json.loads(z.read(prefix+f'truth/{scene}_front_face_centres.json'))
    align=json.loads(z.read(prefix+'alignments.json'))[scene]
print(s['run_id'],scene,s['strategy'],s['termination_reason'])
print('Simulated seconds',s['elapsed_sim_s'],'Verified stop',s['verified_stop'],'Registered',len(targets))
for cm in (10,25):
    result=score_targets(targets,truth,align,cm/100)
    print(f"{cm} cm matches",result['correct_unique_targets'])
