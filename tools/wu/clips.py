"""Copy recorded confirmation scans and bracketing TF messages into small MCAPs."""
import struct,zipfile,hashlib,io,sys,json,bisect
from pathlib import Path
from mcap.reader import make_reader
from mcap.writer import Writer,CompressionType
root=Path('work')
digest=lambda b:hashlib.sha256(b).hexdigest()
sources={};blobs={}
for path in sorted(root.rglob('*')):
 if not path.is_file() or path.name=='metadata.yaml':continue
 name=path.relative_to(root).as_posix()
 sources[name]=digest(path.read_bytes())
 if path.suffix!='.mcap':
  blobs[name]=path.read_bytes();continue
 rid=path.parent.name
 records=json.loads((root/'results'/rid/'targets.json').read_bytes())['records']
 times=sorted(int(s)*10**9+int(ns) for rec in records for ref in rec['image_refs'] for s,ns in [ref[:-4].split('_')])
 stamps=set(times)
 buf=io.BytesIO()
 writer=Writer(buf,compression=CompressionType.ZSTD)
 writer.start(profile='ros2')
 sch={};channels={}
 with path.open('rb') as f:
  reader=make_reader(f)
  packets=[]; tf_times={True:set(),False:set()}
  for schema,chan,msg in reader.iter_messages(topics=['/scan','/tf'],log_time_order=False):
   scan=chan.topic=='/scan'
   if not scan and b'odom\0' not in msg.data:continue
   assert msg.data[:2]==b'\x00\x01'
   # In these recordings each odometry TF message carries a single transform.
   if not scan:assert struct.unpack_from('<I',msg.data,4)[0]==1
   s,ns=struct.unpack_from('<iI',msg.data,4 if scan else 8)
   t=s*10**9+ns
   if scan and t not in stamps:continue
   stream=None if scan else b'base_footprint\0' in msg.data
   if stream is not None:tf_times[stream].add(t)
   packets.append((schema,chan,msg,t,stream))
  # Keep bracketing stamps independently for each transform stream.
  use={}
  for stream,ts in tf_times.items():
   ts=sorted(ts)
   use[stream]=set()
   for tm in times:
    i=bisect.bisect_left(ts,tm)
    use[stream].update(ts[max(i-2,0):i+3])
  for schema,chan,msg,t,stream in packets:
   if stream is not None and t not in use[stream]:continue
   if schema.id not in sch:sch[schema.id]=writer.register_schema(schema.name,schema.encoding,schema.data)
   if chan.id not in channels:channels[chan.id]=writer.register_channel(chan.topic,chan.message_encoding,sch[schema.id],chan.metadata)
   writer.add_message(channels[chan.id],msg.log_time,msg.data,msg.publish_time,msg.sequence)
 writer.finish();blobs[name]=buf.getvalue()
 print(rid,len(buf.getvalue()),flush=True)
with zipfile.ZipFile(sys.argv[1],'w') as z:
 for n,v in sorted(blobs.items()):z.writestr(zipfile.ZipInfo(n),v,compress_type=zipfile.ZIP_DEFLATED)
Path(sys.argv[1]).with_suffix('.json').write_text(json.dumps(dict(full_inputs=sources,clips={n:digest(v) for n,v in blobs.items()}),sort_keys=True,indent=2)+'\n')
