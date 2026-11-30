#!/usr/bin/env python3
"""Offline audit only. Reads truth after the runtime has stopped."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def load_json(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def main():
    import yaml
    from g13_localization.evaluation import score_targets
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('artifact_root', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.artifact_root
    manifest = load_json(root/'abc_results/manifest.json', {})
    run = manifest.get('run_id', 'abc_branch_01')
    logs = root/'abc_results'/run
    results = root/'_c/results'/run
    summary = load_json(results/'summary.json', {})
    events_path = root/'abc_results'/(run+'_diagnostic')/'events.jsonl'
    events = [json.loads(line) for line in events_path.read_text().splitlines()] if events_path.exists() else []
    detections = [r for r in events if r['kind']=='detection']
    mapped = [r for r in events if r['kind']=='mapped']
    nav_path = results/'nav_goals.jsonl'
    nav = [json.loads(line) for line in nav_path.read_text().splitlines()] if nav_path.exists() else []
    finished = [r for r in nav if r.get('event')=='finished' and r.get('kind')=='nav']
    launch = (logs/'launch.log').read_text() if (logs/'launch.log').exists() else ''
    records_path = results/'targets.csv'
    records = list(csv.DictReader(records_path.open())) if records_path.exists() else []
    metadata = load_json(logs/'b_telemetry'/run/'metadata.json', {})
    key = lambda r: (r['stamp_s'], r['target_id'], r['class_label'], r['image_ref'])
    input_counts, output_counts = Counter(map(key,detections)), Counter(map(key,mapped))
    window = (summary.get('start_sim_time',0.), summary.get('end_sim_time',float('inf')))
    mission_events = [r for r in events if window[0]<=r['sim_s']<=window[1]]
    tf = {}
    for edge in ('map->odom', 'odom->base_footprint'):
        rows = [r for r in mission_events if r['kind']=='tf' and r['edge']==edge]
        tf[edge] = dict(receipts=len(rows), max_wall_gap_s=max(
            (b['monotonic_s']-a['monotonic_s'] for a,b in zip(rows,rows[1:])),default=None))
    heartbeats = [r for r in events if r['kind']=='heartbeat']
    steps = [dict(sim_s=b['sim_s'], discrepancy_s=(b['wall_ns']-a['wall_ns'])/1e9-
                  (b['monotonic_s']-a['monotonic_s']))
             for a,b in zip(heartbeats,heartbeats[1:])
             if abs((b['wall_ns']-a['wall_ns'])/1e9-(b['monotonic_s']-a['monotonic_s']))>.1]
    image_tf = [r for r in mission_events if r['kind']=='image_tf' and r['image_stamp_s']>=5.]
    report = dict(scope='One unseeded integration pilot, not formal strategy performance',
        manifest=manifest, mission=summary,
        detections=dict(total=len(detections), valid=sum(r['valid'] for r in detections),
            by_class=dict(Counter(r['class_label'] for r in detections)),
            ids=sorted(set(r['target_id'] for r in detections))),
        mapping=dict(total=len(mapped), valid=sum(r['valid'] for r in mapped),
            valid_by_class=dict(Counter(r['class_label'] for r in mapped if r['valid'])),
            invalid_reasons=dict(Counter(r['invalid_reason'] for r in mapped if not r['valid'])),
            ids=sorted(set(r['target_id'] for r in mapped)),
            original_stamp_preserved=all(r['stamp_s']==r['observation_stamp_s'] for r in mapped),
            input_output_count_mismatches=[dict(key=list(k), detections=input_counts[k], mapped=output_counts[k])
                for k in sorted(input_counts.keys()|output_counts.keys()) if input_counts[k]!=output_counts[k]]),
        navigation=dict(sent=summary.get('navigation_goals'), finished=len(finished),
            succeeded=sum(r.get('status')==4 for r in finished),
            aborted=[r for r in finished if r.get('status')==6],
            controller_tf_future_errors=len(re.findall('Exception in transformPose: Lookup would require extrapolation into the future',launch))),
        recorder_status=metadata.get('status'), tf=tf, clock_steps=steps,
        image_time_tf={target:dict(samples=len(image_tf),unavailable=sum(not r['checks'][target]['ok'] for r in image_tf))
                       for target in ('map','odom')},
        final_record_count=len(records),
        final_evidence_exists={r['target_id']:(logs/'images'/Path(r['image_ref']).name).exists() for r in records},
        shutdown_messages=[line for line in launch.splitlines() if 'process has died' in line])
    # Diagnostic gate fixed before reading predictions. Not the group's frozen scoring rule.
    tolerance = .10
    world = logs/'simulation/config/underground_branch_signs.sdf.xacro'
    if records_path.exists() and world.exists():
        model_world = ET.parse(world).getroot().find('world')
        inventory = {'sign_electric':'ELECTRIC', 'sign_valve':'VALVE', 'sign_exit':'EXIT'}
        truth = []
        for identity,label in inventory.items():
            model = model_world.find(f"model[@name='{identity}']")
            x,y,z,roll,pitch,yaw = map(float,model.findtext('pose').split())
            if roll or pitch:
                raise ValueError('Branch offline audit expects upright signs')
            local = list(map(float,model.findtext("link/visual[@name='graphic']/pose").split()))
            face = [x+math.cos(yaw)*local[0]-math.sin(yaw)*local[1],
                    y+math.sin(yaw)*local[0]+math.cos(yaw)*local[1], z+local[2]]
            truth.append(dict(id=identity, frame='world', position=face, **{'class':label}))
        alignment = dict(x=-2.,y=0.,z=.01,yaw=0.,
            method='Fixed branch spawn world pose (-2,0,0.01,0); planar odometry/map z=0. No target fit.')
        report['offline_evaluation'] = score_targets(records,truth,alignment,tolerance)
        report['offline_evaluation'].update(tolerance_m=tolerance,
            diagnostic_only=True, alignment=alignment, truth=truth,
            truth_method='Graphic face center from unmodified original world model and visual poses, read offline after shutdown')
    report['protocol_passed'] = (len(detections)>0 and any(r['valid'] for r in mapped)
        and report['detections']['ids']==[''] and report['mapping']['ids']==['']
        and report['mapping']['original_stamp_preserved']
        and report['mapping']['invalid_reasons'].get('unexpected_target_or_class',0)==0)
    report['full_mission_passed'] = (summary.get('completed') is True
        and summary.get('verified_stop') is True and summary.get('all_actions_terminal') is True
        and metadata.get('status')=='closed'
        and len(records)==3 and all(report['final_evidence_exists'].values())
        and Counter(r['class_label'] for r in records)==Counter(ELECTRIC=1,VALVE=1,EXIT=1)
        and manifest.get('probe_exit')==0 and manifest.get('harness_exit')==0)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(json.dumps(report,indent=2,allow_nan=False))


if __name__ == '__main__':
    main()
