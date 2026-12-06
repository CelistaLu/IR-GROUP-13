"""Descriptive follow-up using the frozen scorer and archived event logs. No ROS."""
import argparse, json, csv, tempfile, zipfile, hashlib, sys
from collections import Counter
from pathlib import Path

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('repository',type=Path,help='root of the unzipped review repository')
    ap.add_argument('--out',type=Path,default=Path('followup'))
    ap.add_argument('--archive',type=Path,help='optionally supply the full Lu archive')
    args=ap.parse_args()
    repo=args.repository.resolve()
    sys.dont_write_bytecode=True
    sys.path.insert(0,str(repo/'tools'))
    from reproduce import rows,js,lines,write,check,audit_switches,score_targets
    args.out.mkdir(exist_ok=True,parents=True)
    by_board=[]; interrupted=[]; jobs=[]; summary=Counter()
    with tempfile.TemporaryDirectory() as td,zipfile.ZipFile(args.archive or repo/'evidence/formal.zip') as z:
        root=Path(td)
        for name,digest in js(repo/'evidence/files.json').items():
            p=root/name
            check(p.resolve().is_relative_to(root.resolve()),name)
            d=z.read(name)
            check(hashlib.sha256(d).hexdigest()==digest,name)
            p.parent.mkdir(exist_ok=True,parents=True)
            p.write_bytes(d)
        ref=root/'reference/reproduce_scores'
        manifest=rows(root/'run_manifest_36.csv')
        check(len({r['run_id'] for r in manifest})==len(manifest)==36,'IDs')
        for r in manifest:
            scene,policy,run=r['scene'],r['strategy'],r['run_id']
            path=root/r['batch']/'results'/run
            s=js(path/'summary.json')
            targets=rows(path/'targets.csv')
            alignment=js(ref/'alignments.json')[scene]
            truth=js(ref/'truth'/f'{scene}_front_face_centres.json')
            scores={}
            for cm in (10,25):
                scored=score_targets(targets,truth,alignment,cm/100)
                matches={v['matched_truth_id']:v for v in scored['targets'] if v['matched_truth_id']}
                check(len(matches)==int(r[f'matches_{cm}cm']),run)
                scores[cm]=matches
            for sign in truth:
                key=sign['id']
                by_board.append(dict(run_id=run,scene=scene,policy=policy,sign=key,
                    within_10cm=int(key in scores[10]),within_25cm=int(key in scores[25])))
                summary[scene,policy,key,0]+=1
                for cm in scores: summary[scene,policy,key,cm]+=int(key in scores[cm])
            if policy=='proposed':
                reasons=s['proposed_alternatives_by_reason']
                check(set(reasons)<={'switch_applied','no_eligible_frontier','near_goal'},reasons)
                jobs.append(dict(run_id=run,layout=scene,finished_jobs=sum(reasons.values()),
                     no_eligible_frontier=reasons.get('no_eligible_frontier',0),
                     near_goal=reasons.get('near_goal',0),applied=reasons.get('switch_applied',0)))
                if args.archive:
                    member = (path.relative_to(root) / 'adapter.jsonl').as_posix()
                    records=(json.loads(line) for line in z.read(member).splitlines())
                    check(Counter(o['reason'] for o in records if o['event']=='proposed_alternative_result')==reasons,run)
            for change in audit_switches(path,s):
                if change['interruption']!='CANDIDATE':continue
                tr=lines(path/'transitions.jsonl')
                tok=change['first_token']
                # Link this specific cancellation by token, then the candidate by timestamp.
                c=[t for t in tr if t['event']=='CANDIDATE' and any(a['kind']=='CANCEL_NAV' and a['data']['nav_token']==tok for a in t['actions'])]
                check(len(c)==1,run)
                when=c[0]['at']
                found=[e['data'] for e in lines(path/'events.jsonl') if e['kind']=='CANDIDATE' and e['at']==when]
                check(len(found)==1,run)
                v=found[0]
                cand=dict(target_id=v['target_id'],class_label=v['class_label'],frame_id='map',
                          **dict(zip('xyz',v['position'])))
                # Match the candidate alone to its nearest same-class board for diagnosis.
                # Use actual distances and report both, never loosen a formal inventory gate.
                import math
                check(alignment['yaw']==0,'expected zero yaw')
                world=[cand[k]+alignment[k] for k in 'xyz']
                options=sorted((math.dist(world,t['position']),t['id']) for t in truth if t['class']==v['class_label'])
                check(len(options)==2 and options[0][0]<options[1][0],run)
                (distance,board),(second,_)=options
                match=scores[25][board]
                tid=match['target_id']
                registered=[(t['at'],a['data']) for t in tr for a in t['actions'] if a['kind']=='SUBMIT_REGISTRATION' and a['data']['target_id']==tid]
                check(len(registered)==1 and registered[0][0]>when and registered[0][1]['confirm_source']=='near',run)
                record=next(x for x in targets if x['target_id']==tid)
                check(math.dist([float(record[k]) for k in 'xyz'],registered[0][1]['evidence']['position'])<1e-7,run)
                interrupted.append(dict(run_id=run,nav_token=tok,request_elapsed_s=change['request_elapsed_s'],
                    candidate_time_s=when,temporary_id=cand['target_id'],board=board,
                    nearest_m=round(distance,5),other_m=round(second,5),final_id=tid,
                    submit_time_s=registered[0][0],delay_s=round(registered[0][0]-when,3),
                    final_error_cm=round(match['position_error_m']*100,3),within_10cm=int(board in scores[10])))
    aggregate=[dict(scene=k[0],policy=k[1],sign=k[2],runs=n,within_10cm=summary[(*k[:3],10)],within_25cm=summary[(*k[:3],25)]) for k,n in sorted(summary.items()) if k[-1]==0]
    check(len(interrupted)==4 and len(by_board)==180 and len(aggregate)==30 and len(jobs)==18,'sizes')
    for name,data in [('boards_by_run',by_board),('boards',aggregate),('interruptions',interrupted),('search_jobs',jobs)]:
        write(args.out/f'{name}.csv',data)
    print('Verified 36 run scores at both gates, 180 truth opportunities, 18 Proposed run summaries and 4 candidate interruptions.')
if __name__=='__main__':main()
