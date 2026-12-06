"""Summarise Wu's records or run his unchanged pose fit using ROS 2 Jazzy."""
import argparse,csv,hashlib,io,json,math,os,statistics,subprocess,sys,tempfile,zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/'evidence/wu'
SRC=ROOT/'tools/wu/laser_refit.py'
SHA='4c3428a40f5f864d79a36a7af34d2e1cd2c84944a157265225b7735d8812473f'

def check(v,msg):
    if not v:raise ValueError(msg)

def keyed(it):
    out={}
    for r in it:
        key=(r['run'],r['target'])
        check(key not in out,key)
        out[key]=r
    return out

def recorded(alt=False):
    f=DATA/'laser_pose_refit_20261206.zip'
    check(hashlib.sha256(f.read_bytes()).hexdigest()==SHA,'Wu archive checksum')
    ending=('_inc_6.28_over_360' if alt else '')+'.jsonl'
    with zipfile.ZipFile(f) as z:
        check(z.read('laser_pose_refit/laser_refit.py')==SRC.read_bytes(),'Wu source mismatch')
        return keyed(json.loads(line) for p in ('refit_results','d2_original_blocked_20261206/refit_original_blocked')
                     for line in z.read('laser_pose_refit/'+p+ending).splitlines())

def inspect(wd=None):
    manifest=json.loads((DATA/'clips.json').read_text())['clips']
    with zipfile.ZipFile(DATA/'clips.zip') as z:
        check(sorted(z.namelist())==sorted(manifest),'clip inventory')
        for n,digest in manifest.items():
            b=z.read(n)
            check(hashlib.sha256(b).hexdigest()==digest,'clip checksum '+n)
            if wd:
                path=wd/n
                check(path.resolve().is_relative_to(wd.resolve()),n)
                path.parent.mkdir(parents=True,exist_ok=True)
                path.write_bytes(b)

def compare(ref,got):
    check(got.keys()==ref.keys(),'registrations')
    diffs=[]
    for k,x in ref.items():
        y=got[k]
        check(x['truth']==y['truth'] and abs(x['formal_err']-y['formal_err'])<1e-10,k)
        check(len(x['frames'])==len(y['frames'])==3,k)
        for a,b in zip(x['frames'],y['frames']):
            check(a['ref']==b['ref'] and a['scan_dt']==b['scan_dt']==0 and a['n']==b['n'],k)
            diff=100*abs(a['corrected_err']-b['corrected_err'])
            check(math.isfinite(diff) and diff<=.05 and (a['corrected_err']<=.1)==(b['corrected_err']<=.1),(k,diff))
            diffs.append(diff)
    print(f'Compared {len(diffs)} frames with Wu. Maximum absolute difference {max(diffs):.5f} cm.')

def run(wd,ref,alt):
    runs=sorted({k[0] for k in ref})
    def one(rid):
        scene='loop' if '_loop_' in rid else 'blocked'
        out=wd/(rid+'.jsonl')
        args=[sys.executable,'-I',str(SRC),str(wd/'world'/(scene+'.xml')),str(wd/'results'/rid),
              str(wd/'bags'/rid/'slam_inputs_0.mcap'),str(wd/'score'),str(out)]
        if alt:args+=['6.28/360']
        subprocess.run(args,env={**os.environ,'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},check=True,stdout=subprocess.DEVNULL)
        return [json.loads(l) for l in out.read_text().splitlines()]
    with ThreadPoolExecutor(max_workers=2) as pool:
        got=keyed(r for batch in pool.map(one,runs) for r in batch)
    compare(ref,got)
    return got

def summary(rows):
    last=lambda r:100*r['frames'][-1]['corrected_err']
    before=[100*r['formal_err'] for r in rows]
    after=[last(r) for r in rows]
    return dict(runs=len({r['run'] for r in rows}),registrations=len(rows),frames=sum(len(r['frames']) for r in rows),
                over_10cm_before=sum(v>10 for v in before),over_10cm_after=sum(v>10 for v in after),
                median_before_cm=round(statistics.median(before),2),median_after_cm=round(statistics.median(after),2),
                max_after_last_cm=round(max(after),2),max_after_any_cm=round(max(100*f['corrected_err'] for r in rows for f in r['frames']),2),
                larger_error_after=sum(x>y for x,y in zip(after,before)))

def audit(ref):
    with zipfile.ZipFile(ROOT/'evidence/formal.zip') as z:
        table=list(csv.DictReader(io.StringIO(z.read('target_matches_at_25cm.csv').decode('utf-8-sig'))))
        match={(r['run_id'],r['target_id']):r for r in table if 'branch' not in r['run_id']}
        truth={r['id']:r['position'] for r in json.loads(z.read('reference/reproduce_scores/truth/loop_front_face_centres.json'))}
        check(match.keys()==ref.keys(),'formal target identities')
        for k,r in ref.items():
            m=match[k]
            check(not m['matched_truth_id'] or m['matched_truth_id']==r['truth'],k)
            err=math.dist(json.loads(m['world_position']),truth[r['truth']])
            check(abs(err-r['formal_err'])<1e-10 and len(r['frames'])==3,k)
    rows=list(ref.values())
    groups={'combined':rows,'initial':[r for r in rows if not r['run'].startswith('d_v4_blocked_')],
            'd2':[r for r in rows if r['run'].startswith('d_v4_blocked_')]}
    report={k:summary(v) for k,v in groups.items()}
    for k,n in zip(groups,[(24,122,24),(18,95,19),(6,27,5)]):
        s=report[k]
        check((s['runs'],s['registrations'],s['over_10cm_before'])==n and s['max_after_any_cm']<10,k)
    e04=ref[('d_v4_blocked_proposed_02','C_ELECTRIC_2')]
    report['e04_last_cm']=round(e04['frames'][-1]['corrected_err']*100,2)
    return report

def saved(out):
    inspect()
    report=audit(recorded())
    check(report['e04_last_cm']==1.68, 'E04')
    Path(out).write_text(json.dumps(report,indent=2)+'\n')
    print('Verified Wu’s saved results against the original 122 registrations in 24 trials.')

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--rerun',action='store_true',help='recompute all 366 frames, requires ROS 2 Jazzy')
    ap.add_argument('--alternate-angle',action='store_true',help='use 6.28/360 as in Wu’s sensitivity check')
    ap.add_argument('--write-frames',type=Path,help='save the records to a new JSONL file')
    args=ap.parse_args()
    r=recorded(args.alternate_angle)
    with tempfile.TemporaryDirectory() as wd:
        inspect(Path(wd) if args.rerun else None)
        if args.rerun:r=run(Path(wd),r,args.alternate_angle)
    result=audit(r)
    if args.write_frames:
        with args.write_frames.open('x') as f:
            for x in r.values():print(json.dumps(x),file=f)
    print(json.dumps(result,indent=2))
