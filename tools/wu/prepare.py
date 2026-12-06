"""Stage Wu’s inputs in a new work/ directory from the two team archives."""
import zipfile,json,csv,io,sys,tarfile
from pathlib import Path
root=Path('work')
root.mkdir(exist_ok=False)
def write(name,data):
 p=root/name
 if not p.resolve().is_relative_to(root.resolve()):raise ValueError(name)
 p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(data)
with zipfile.ZipFile(sys.argv[1]) as z:
 rows=lambda k:list(csv.DictReader(io.StringIO(z.read(k).decode('utf-8-sig'))))
 runs=[r for r in rows('run_manifest_36.csv') if r['scene']!='branch']
 targets=rows('target_matches_at_25cm.csv')
 truth='reference/reproduce_scores/truth/loop_front_face_centres.json'
 write('score/truth_loop_face_centre.json',z.read(truth))
 for r in runs:
  rid=r['run_id'];scene=r['scene']
  g=r['batch']+'/'+rid[0]+'_runs/'+rid+'/'
  prefix=r['batch']+'/results/'+rid+'/'
  for n in ('targets.json','observations.jsonl'):
   write('results/'+rid+'/'+n,z.read(prefix+n))
  ts=[dict(target_id=x['target_id'],matched_truth_id=x['matched_truth_id'] or None,world_position=json.loads(x['world_position'])) for x in targets if x['run_id']==rid]
  write('score/eval/'+rid+'_tol025cm.json',json.dumps({'targets':ts}).encode())
  if rid.startswith('d_v4_blocked'): continue
  sdf='underground_'+('blocked' if scene=='blocked' else 'loop_obstacles_signs')+'.sdf.xacro'
  data=z.read(g+'simulation/config/'+sdf)
  path='world/'+scene+'.xml'
  if (root/path).exists():assert (root/path).read_bytes()==data
  write(path,data)
  for n in ('slam_inputs_0.mcap','metadata.yaml'):
   write('bags/'+rid+'/'+n,z.read(g+'slam_inputs/'+n))
with tarfile.open(sys.argv[2],'r|gz') as t:
 for m in t:
  if m.isfile() and m.name.startswith('d_runs/d_v4_blocked_') and '/slam_inputs/' in m.name:
   write('bags/'+m.name.split('/')[1]+'/'+m.name.split('/')[-1],t.extractfile(m).read())
assert len(list((root/'bags').glob('*/*.mcap')))==24
