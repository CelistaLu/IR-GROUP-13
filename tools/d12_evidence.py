"""Read the verified original D supplement, separately from the scoring archive."""
import hashlib,json,zipfile
from pathlib import Path
E=Path(__file__).resolve().parents[1]/'evidence'

def supplement():
    hashes=json.loads((E/'d12_files.json').read_text())
    with zipfile.ZipFile(E/'d12.zip') as z:
        if sorted(z.namelist())!=sorted(hashes):
            raise ValueError('D supplement inventory')
        blobs={name:z.read(name) for name in hashes}
    for name,v in blobs.items():
        if hashes[name]!=hashlib.sha256(v).hexdigest():
            raise ValueError('D supplement checksum '+name)
    return blobs

def add_snapshots(root):
    blobs=supplement()
    runs=json.loads(blobs['audit.json'])['runs']
    if len(runs)!=12 or len({r['run_id'] for r in runs})!=12:
        raise ValueError('D run inventory')
    for row in runs:
        rid=row['run_id']
        folder=Path('01_original/d_runs')/rid
        if not rid.startswith('d_v4_') or Path(rid).name!=rid or not (root/folder/'test_result.json').is_file():
            raise ValueError(rid)
        rel=folder/'slam_actual_params.json'
        data=blobs[rel.as_posix()]
        if hashlib.sha256(data).hexdigest()!=row['snapshot_sha256'] or json.loads(data)['state']!='active':
            raise ValueError(rid+' snapshot')
        (root/rel).write_bytes(data)
