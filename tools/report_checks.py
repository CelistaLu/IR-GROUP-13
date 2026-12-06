"""Check the report's trial labels, timing language and diagnostic subsets."""
import argparse, math, re, json, zipfile, csv, io
from pathlib import Path
from reproduce import check, rows, write, ROOT

def slot(run):
    m=re.search(r'_(\d+)(?:_rerun)?$',run)
    check(m is not None,run)
    return int(m[1])

def trial_label(r):
    batch={'01_original':'orig.', '02_additional':'add.'}[r['batch']]
    extra=' (rerun)' if r['run_id'].endswith('_rerun') else ''
    return f"{r['scene'].title()} / {batch} {slot(r['run_id'])}{extra}"

def check_report(out, archive):
    from d12_evidence import supplement
    extra=supplement()
    runs=rows(out/'runs.csv')
    ids={r['run_id']:r for r in runs}
    table=rows(out/'table1.csv')
    for row in table:
        scores=[]
        for batch in ('01_original','02_additional'):
            rr=sorted([r for r in runs if r['batch']==batch and r['strategy']==row['strategy'] and r['scene']==row['scene']],key=lambda r:slot(r['run_id']))
            check([slot(r['run_id']) for r in rr]==[1,2,3],row)
            scores.append(' '.join(r['matches_10cm'] for r in rr))
            row['strict_'+batch]=sum(int(r['matches_10cm']) for r in rr)
        row['primary_per_run_manifest_order']=row['primary_per_run']
        row['primary_per_run']=' | '.join(scores)
        blocked=row['scene']=='blocked'
        row['n_display']=row['truth_opportunities']+(' ('+row['observable_opportunities']+')' if blocked else '')
        row['full_display']='n/a' if blocked else row['completed']+'/6'
        row['time_display']='n/a' if blocked else round(float(row['completed_median_s']))
    write(out/'table1.csv',table)
    t2=rows(out/'table2.csv')
    for r in t2:r['trial_label']=trial_label(ids[r['run_id']])
    write(out/'table2.csv',t2)
    near=[];v03=[];coverage=[];outliers=[]
    boards=rows(out/'boards_by_run.csv')
    with zipfile.ZipFile(archive) as z:
        root='reference/reproduce_scores/'
        truth=json.loads(z.read(root+'truth/loop_front_face_centres.json'))
        align=json.loads(z.read(root+'alignments.json'))['loop']
        origin=[align[k] for k in 'xyz']
        def closest(label,xyz):
            pos=[a+b for a,b in zip(origin,xyz)]
            return min((math.dist(pos,t['position']),t['id']) for t in truth if t['class']==label)
        for r in runs:
            rid=r['run_id']; group=r['batch']+'/results/'+rid+'/'
            def data(n):return list(map(json.loads,z.read(group+n+'.jsonl').splitlines()))
            s=json.loads(z.read(group+'summary.json'))
            count=s.get('proposed_alternatives_by_reason',{}).get('near_goal',0)
            events=data('events') if count or r['scene']=='blocked' else []
            ticks=[e for e in events if e['kind']=='TICK' and e['data'].get('robot_pose')]
            if count:
                results=[e for e in data('adapter') if e['event']=='proposed_alternative_result' and e['reason']=='near_goal']
                check(len(results)==count,rid)
                for e in results:
                    goal=e['old_goal']['data']
                    def sample(t):
                        v=min(ticks,key=lambda x:abs(x['at']-t))
                        return v['at'],math.dist(v['data']['robot_pose'][:2],[goal['x'],goal['y']])
                    at0,d0=sample(e['produced_at']);at1,d1=sample(e['at'])
                    exposed=sum((t['data'].get('alternative') or {}).get('produced_at')==e['produced_at'] and (t['data'].get('alternative') or {}).get('nav_token')==e['nav_token'] for t in ticks)
                    check(d1<2,(rid,d1))
                    near.append(dict(run_id=rid,token=e['nav_token'],produced_s=e['produced_at'],sample0_s=at0,distance0_m=d0,discard_s=e['at'],sample1_s=at1,distance1_m=d1,ticks_with_result=exposed))
            if r['scene']=='blocked':
                cross=next(v['at'] for v in ticks if v['data']['robot_pose'][0]>6)
                first=next((v['at'] for v in events if v['kind']=='CANDIDATE' and v['data']['class_label']=='VALVE' and closest('VALVE',v['data']['position'])[1].endswith('valve_03')),None)
                nav=[v for v in data('nav_goals') if first and v['event']=='sent' and v.get('kind')=='nav' and v['at']<first]
                kind=nav[-1]['goal']['data']['kind'] if nav else ''
                final=next(b for b in boards if b['run_id']==rid and b['sign'].endswith('valve_03'))
                bypass=first is None or cross<first
                v03.append(dict(run_id=rid,policy=r['strategy'],x6_s=cross,first_candidate_s=first,last_nav_kind=kind,bypass=bypass,matched_25cm=int(final['within_25cm'])))
            bag=f"{r['batch']}/{rid[0]}_runs/{rid}/slam_inputs/metadata.yaml"
            inc=r['scene']=='loop' or (r['scene']=='blocked' and r['batch']=='02_additional')
            misses=int(r['registered'])-int(r['matches_10cm'])
            check(not inc or bag in z.namelist(),rid)
            new=r['scene']=='blocked' and r['batch']=='01_original'
            if misses and not inc:check(new and bag in extra,rid)
            coverage.append(dict(run_id=rid,trial_label=trial_label(r),policy=r['strategy'],scan_metadata=bag in z.namelist(),initial_wu_scope=inc,refit_scope=inc or new,scan_metadata_in_d12=bag in extra,independent_refit_scope=new,registered=int(r['registered']),above_10cm=misses))
            if r['scene']=='loop':
                for v in csv.DictReader(io.StringIO(z.read(group+'targets.csv').decode('utf-8-sig'))):
                    error,board=closest(v['class_label'],[float(v[k]) for k in 'xyz'])
                    if error>.25:outliers.append(dict(run_id=rid,board=board,registration=v['target_id'],error_cm=100*error))
    check(len(near)==4 and len(v03)==12 and len(outliers)==1,'record counts')
    for policy,num in [('baseline',2),('proposed',0)]:
        selected=[r for r in v03 if r['policy']==policy and r['bypass']]
        check(len(selected)==3 and sum(r['matched_25cm'] for r in selected)==num, policy)
        check(all(r['last_nav_kind']=='wall_view' for r in selected if r['matched_25cm']),policy)
    subset=[r for r in coverage if r['initial_wu_scope']]
    combined=[r for r in coverage if r['refit_scope']]
    check((len(combined),sum(r['registered'] for r in combined),sum(r['above_10cm'] for r in combined))==(24,122,24),'combined Wu refit')
    check((len(subset),sum(r['registered'] for r in subset),sum(r['above_10cm'] for r in subset))==(18,95,19),'refit inputs')
    check(sum(r['above_10cm'] for r in coverage)==24,'strict errors')
    for name,rr in [('near_goal',near),('v03_blocked',v03),('refit_scope',coverage),('loop_outlier',outliers)]:write(out/(name+'.csv'),rr)
