"""Rebuild the formal results and audit every switched navigation goal."""
from pathlib import Path
import argparse, csv, hashlib, json, math, subprocess, sys, tempfile, zipfile
from types import SimpleNamespace
from statistics import median
from collections import defaultdict

ROOT = Path(__file__).resolve().parents[1]
TEAM = ROOT/'06_experiments/mission_integration_20261124'
FREEZE = ROOT/'05_validation/results/c_freeze_20261203_v4'
sys.path[:0] = [str(ROOT/'03_src'), str(TEAM/'members/yuxuan_lu/localization/src/g13_localization')]
from g13_localization.evaluation import score_targets
from mission_control.strategies import Goal, AlternativeResult, ReassessmentContext, BaselineStrategy, ProposedStrategy

def check(value, label):
    if not value:
        raise ValueError(label)

def js(p): return json.loads(p.read_bytes())
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f: return list(csv.DictReader(f))
def lines(p): return [json.loads(s) for s in p.read_text().splitlines()]
def write(p, rr):
    with p.open('w', newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rr[0]))
        w.writeheader()
        w.writerows(rr)

def goal(d): return Goal(d['goal_id'],SimpleNamespace(**d['data']))

def audit_switches(path, s):
    tr=lines(path/'transitions.jsonl')
    req=[x for x in tr if x['reason']=='strategy_requested_switch']
    app=[x for x in tr if x['reason']=='strategy_switch_applied']
    check(len(req)==len(app)==s['effective_goal_switches']==s['goal_switch_requests'],path)
    if not req: return []
    events=lines(path/'events.jsonl')
    nav=lines(path/'nav_goals.jsonl')
    result=[]
    for i,(x,y) in enumerate(zip(req,app)):
        now=x['at']
        cancel=next(a for a in x['actions'] if a['kind']=='CANCEL_NAV')
        token=cancel['data']['nav_token']
        old=next(n for n in nav if n['event']=='sent' and n['token']==token)
        tick=next(e['data'] for e in events if e['kind']=='TICK' and e['at']==now)
        alt=tick['alternative']
        repl=goal(alt['replacement'])
        v=AlternativeResult(**{**alt,'replacement':repl})
        check(now<y['at'] and y['event']=='CANCEL_ACK',path)
        send=next(a for a in y['actions'] if a['kind']=='SEND_NAV')
        check(send['data']['goal']==alt['replacement'],path)
        origin=next(t for t in tr if any(a['kind']=='SEND_NAV' and a['token']==token for a in t['actions']))
        context=ReassessmentContext(now,goal(old['goal']),origin['at'],{**tick,'nav_token':token,'alternative':v},
                                    origin['reason']=='strategy_switch_applied',i)
        check(BaselineStrategy().reassess(context).replacement is None and
              ProposedStrategy().reassess(context).replacement==repl,path)
        finishes=[e for e in nav if e.get('kind')=='nav' and e['event']=='finished' and
                  e['goal']['goal_id']==repl.goal_id and e['at']>=y['at']]
        first=finishes[0]
        check(first['token']==send['token'],path)
        sent=next(n for n in nav if n['event']=='sent' and n['token']==first['token'])
        check(sent['goal']['goal_id']==repl.goal_id,path)
        gain=next(n for n in nav if n['event']=='viewpoint_observed' and n['token']==first['token'])
        check(gain['fresh_map'],path)
        cause=next((t['event'] for t in tr if any(a['kind']=='CANCEL_NAV' and a['data']['nav_token']==first['token'] for a in t['actions'])), '')
        success=next((n for n in finishes if n['status']==4 and not n['cancel_requested']),None)
        result.append(dict(run_id=path.name,request_elapsed_s=round(now-s['start_sim_time'],3),
           old_goal=old['goal']['goal_id'],new_goal=repl.goal_id,old_gain_m2=v.current_gain_m2,
           new_gain_m2=repl.data.expected_gain_m2,baseline_replay='hold',proposed_replay=repl.goal_id,
           request_to_send_s=round(sent['at']-now,3),first_token=first['token'],first_status=first['status'],
           interruption=cause,first_local_gain_m2=round(gain['observed_gain_m2'],3),
           first_travel_m=round(gain['travel_m'],3),nav_attempts=len(finishes),new_goal_reached=success is not None,
           first_success_attempt=finishes.index(success)+1 if success else '',success_token=success['token'] if success else '',request_to_success_s=round(success['at']-now,3) if success else ''))
    return result

def reproduce(data,out):
    reference=data/'reference/reproduce_scores'
    manifest=rows(data/'run_manifest_36.csv')
    ids={x['run_id'] for x in manifest}
    check(len(ids)==len(manifest)==36 and ids.isdisjoint(x['run_id'] for x in rows(data/'excluded_attempt.csv')), 'run IDs')
    groups=defaultdict(list)
    runs=[]; switches=[]; logs=[]
    for x in manifest:
        scene=x['scene']; policy=x['strategy']; rid=x['run_id']
        b=data/x['batch']; path=b/'results'/rid; log=b/(rid[0]+'_runs')/rid
        s=js(path/'summary.json')
        check((s['run_id'],s['scene'],s['strategy'])==(rid,scene,policy),rid)
        check(js(log/'test_result.json')['status']=='passed' and s['verified_stop'],rid)
        proc=subprocess.run([sys.executable,str(FREEZE/'check_c_freeze.py'),'--log',str(log),'--results',str(path)],capture_output=True,text=True)
        check(proc.returncode==0,proc.stdout+proc.stderr)
        logs.append(proc.stdout)
        truth=js(reference/'truth'/f'{scene}_front_face_centres.json')
        alignment=js(reference/'alignments.json')[scene]
        targets=rows(path/'targets.csv')
        events=audit_switches(path,s)
        switches.extend(events)
        r=dict(run_id=rid,scene=scene,strategy=policy,batch=x['batch'],registered=len(targets),effective_switches=len(events),
               elapsed_sim_s=s['elapsed_sim_s'],distance_m=s['distance_m'],termination=s['termination_reason'],
               live_slam_snapshot_in_archive=int((log/'slam_actual_params.json').is_file()))
        for cm in (10,11,25):
            score=score_targets(targets,truth,alignment,cm/100)
            r[f'matches_{cm}cm']=score['correct_unique_targets']
        for k,val in r.items():
            if k not in x: continue
            check(math.isclose(float(x[k]),val,abs_tol=.00001) if isinstance(val,(int,float)) else x[k]==val,(rid,k,val,x[k]))
        r.update(provisional=s['provisional_count'],fallback=s['far_fallback_count'],jumps=s['localization_jump_count'])
        groups[scene,policy].append(r); runs.append(r)
    expected=rows(data/'switch_requests.csv')
    key=lambda x:(x['run_id'],x['new_goal'])
    check(len(expected)==len(switches),'event count')
    for a,b in zip(sorted(expected,key=key),sorted(switches,key=key)):
        for k in a.keys() & b.keys():
            check(math.isclose(float(a[k]),b[k],abs_tol=.00001) if type(b[k])==float else a[k]==str(b[k]), (k,b[k],a[k]))
    table=[]
    for e in rows(data/'group_scores.csv'):
        scene=e['scene']; policy=e['strategy']
        rr=groups.pop((scene,policy))
        check(len(rr)==6,(scene,policy))
        comp=[r['elapsed_sim_s'] for r in rr if r['termination']=='all_required_ids_registered']
        d=dict(scene=scene,strategy=policy,runs=len(rr),truth_opportunities=(3 if scene=='branch' else 6)*len(rr),
               observable_opportunities={'branch':3,'loop':6,'blocked':5}[scene]*len(rr))
        for k in ['registered','matches_10cm','matches_25cm','effective_switches']:
            d[k]=sum(r[k] for r in rr)
        check({k:str(v) for k,v in d.items()}==e,d)
        # Restricted time to full inventory assigns 600 to incomplete missions.
        times=[min(r['elapsed_sim_s'],600) if r['termination']=='all_required_ids_registered' else 600 for r in rr]
        d.update(completed=len(comp),completed_median_s=median(comp) if comp else '',
            capped_mean_s=sum(times)/len(times),distance_median_m=median(r['distance_m'] for r in rr),
            primary_per_run=' '.join(str(r['matches_10cm']) for r in rr))
        table.append(d)
    check(not groups,'missing group')
    out.mkdir(exist_ok=True,parents=True)
    write(out/'table1.csv',table);write(out/'runs.csv',runs);write(out/'switches.csv',switches)
    (out/'freeze.txt').write_text(''.join(logs))
    print('Verified 36 runs, six groups and',len(switches),'switches. SLAM snapshots missing in',
          sum(1-r['live_slam_snapshot_in_archive'] for r in runs),'runs. Outputs in',out)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive',type=Path,default=ROOT/'evidence/formal.zip')
    p.add_argument('--out',type=Path,default=ROOT/'derived')
    args=p.parse_args()
    for name,digest in js(FREEZE/'c_freeze_manifest.json')['mission_source_sha256'].items():
        check(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,name)
    for name,digest in js(TEAM/'teammate_sources_sha256.json').items():
        b=(TEAM/name.replace(chr(92),'/')).read_bytes()
        check(digest in {hashlib.sha256(v).hexdigest() for v in (b,b.replace(b'\n',b'\r\n'))},name)
    with tempfile.TemporaryDirectory() as td, zipfile.ZipFile(args.archive) as z:
        for name,digest in js(ROOT/'evidence/files.json').items():
            blob=z.read(name)
            check(hashlib.sha256(blob).hexdigest()==digest,name)
            dest=Path(td)/name
            dest.parent.mkdir(exist_ok=True,parents=True)
            dest.write_bytes(blob)
        reproduce(Path(td),args.out)
