"""Rebuild the small D supplement from Ren's original tar and Lu's 36-run ZIP."""
import argparse,csv,io,json,zipfile,tarfile,hashlib,math
from pathlib import Path
from collections import Counter
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
import yaml
def sha(b):return hashlib.sha256(b).hexdigest()
def rows(data):return list(csv.DictReader(io.StringIO(data.decode('utf-8-sig'))))
def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def js(obj):return (json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
def check(v,label):
    if not v:raise ValueError(label)
def collect(tar,full,evidence,out):
    checks=[];samples=[];blobs={}
    with zipfile.ZipFile(full) as z,zipfile.ZipFile(evidence/'formal.zip') as compact:
        runs=[r for r in rows(z.read('run_manifest_36.csv')) if r['run_id'].startswith('d_v4_')]
        check(len(runs)==12,'12 original runs')
        files={}
        with tarfile.open(tar,'r|gz') as t:
            for m in t:
                if m.isfile() and (m.name.endswith(('test_context.json','test_result.json','slam_actual_params.json')) or '/slam_inputs/' in m.name or ('/images/' in m.name and '01_original/'+m.name in compact.namelist())):
                    check(m.name not in files,m.name)
                    files[m.name]=t.extractfile(m).read()
        for run in runs:
            rid=run['run_id'];prefix='d_runs/'+rid+'/';base='01_original/'+prefix;results='01_original/results/'+rid+'/'
            for name in ('test_context.json','test_result.json'):
                check(files[prefix+name]==z.read(base+name)==compact.read(base+name),rid+' '+name)
            raw=files[prefix+'slam_actual_params.json']
            par=json.loads(raw)
            check(par['state']=='active' and par['node']=='/slam_toolbox',rid)
            blobs[base+'slam_actual_params.json']=raw
            meta=files[prefix+'slam_inputs/metadata.yaml']
            info=yaml.safe_load(meta)['rosbag2_bagfile_information']
            blobs[base+'slam_inputs/metadata.yaml']=meta
            name,=info['relative_file_paths']
            data=files[prefix+'slam_inputs/'+name]
            expected={t['topic_metadata']['name']:t['message_count'] for t in info['topics_with_message_count']}
            counts=Counter()
            reader=make_reader(io.BytesIO(data),validate_crcs=True,decoder_factories=[DecoderFactory()])
            for _,channel,_ in reader.iter_messages(log_time_order=False):counts[channel.topic]+=1
            check(counts==expected and sum(counts.values())==info['message_count'],rid+' counts')
            check(z.read(results+'targets.csv')==compact.read(results+'targets.csv'),rid+' targets')
            targets=rows(z.read(results+'targets.csv'))
            for row in targets:
                path='images/'+row['image_ref']
                check(files[prefix+path]==compact.read(base+path),rid+' photo')
            transforms={}
            for msg in reader.iter_decoded_messages(topics=['/tf_static']):
                for tr in msg.decoded_message.transforms:transforms[tr.child_frame_id]=tr
            offsets=[0.,0.]
            for child,parent in [('base_scan','base_link'),('base_link','base_footprint')]:
                tr=transforms[child];q=tr.transform.rotation
                check(tr.header.frame_id==parent and abs(q.w)>0.999999,rid+' TF')
                offsets[0]+=tr.transform.translation.x;offsets[1]+=tr.transform.translation.y
            scans=[s.decoded_message for s in reader.iter_decoded_messages(topics=['/scan'])]
            times=[stamp(s) for s in scans]
            check(len(times)==counts['/scan'] and all(a<b for a,b in zip(times,times[1:])),rid+' stamps')
            tel=z.read(results+'telemetry.jsonl')
            poses={round(e['image_stamp']*1e9):e['robot_pose'] for e in map(json.loads,tel.splitlines()) if e.get('event')=='camera_view_pose'}
            obs=z.read(results+'observations.jsonl')
            entries=list(map(json.loads, obs.splitlines()))
            checks.append(dict(observations_sha256=sha(obs),run_id=rid,snapshot_sha256=sha(raw),state=par['state'],metadata_sha256=sha(meta),mcap_sha256=sha(data),mcap_bytes=len(data),messages=sum(counts.values()),scans=len(scans),first_scan_ns=times[0],last_scan_ns=times[-1],photos=len(targets),telemetry_sha256=sha(tel)))
            for row in targets:
                sec,ns=row['image_ref'].removesuffix('.png').split('_')
                tm=int(sec)*10**9+int(ns)
                i=min(range(len(times)),key=lambda j:abs(times[j]-tm))
                check(tm in poses and abs(times[i]-tm)<=110_000_000,rid+' image time '+str(tm))
                if run['scene']!='blocked':continue
                vectors=[e['observation']['position'] for e in entries if e.get('associated_id')==row['target_id'] and e['observation'].get('image_ref')==row['image_ref']]
                check(vectors and min(math.dist(v,[float(row[k]) for k in 'xyz']) for v in vectors)<1e-10,rid+' image position')
                check(times[i]==tm and 0<i<len(scans)-1,rid+' exact scan')
                frame=[]
                for j in [i-1,i,i+1]:
                    scan=scans[j]
                    check(scan.header.frame_id=='base_scan',rid)
                    frame.append(dict(stamp_ns=times[j],angle_min=scan.angle_min,angle_increment=scan.angle_increment,
                                      ranges=[float(x) if math.isfinite(x) and scan.range_min<x<scan.range_max else None for x in scan.ranges]))
                samples.append(dict(run_id=rid,target_id=row['target_id'],image_ref=row['image_ref'],image_ns=tm,
                                    robot_pose=poses[tm],laser_xy=offsets,scans=frame))
            print(rid,len(scans),flush=True)
    check(len(samples)==27 and sum(r['photos'] for r in checks)==45,'coverage')
    blobs['blocked_samples.json']=js(samples)
    blobs['audit.json']=js(dict(source_tar_sha256=sha(Path(tar).read_bytes()),source_zip_sha256=sha(Path(full).read_bytes()),runs=checks))
    out.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(out/'d12.zip','w',compression=zipfile.ZIP_DEFLATED) as z:
        for k,v in sorted(blobs.items()):z.writestr(zipfile.ZipInfo(k),v,compress_type=zipfile.ZIP_DEFLATED)
    (out/'d12_files.json').write_text(json.dumps({k:sha(v) for k,v in blobs.items()},indent=2,sort_keys=True)+'\n')
if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    for n in ('tar','full','evidence','out'):a.add_argument(n,type=Path)
    collect(**vars(a.parse_args()))
