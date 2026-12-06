"""Check final registration image references, SHA-256 and decoded PNG data."""
import csv, hashlib, io, json, zipfile
from pathlib import Path
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
E = ROOT/'evidence'

def read(data):
    return csv.DictReader(io.StringIO(data.decode('utf-8-sig')))

def require(condition, message):
    if not condition:
        raise ValueError(message)

def verify(data, digest, name):
    require(hashlib.sha256(data).hexdigest()==digest, f'Image hash mismatch {name}')
    with Image.open(io.BytesIO(data)) as im:
        require(im.format=='PNG' and im.size==(320,240), f'Unexpected image {name}')
        im.verify()
    with Image.open(io.BytesIO(data)) as im:
        im.load()

def main():
    refs={}
    for r in read((E/'notes/image_index.csv').read_bytes()):
        key=(r['batch'],r['run_id'],r['target_id'])
        require(key not in refs,key)
        refs[key]=r
    hashes=json.loads((E/'files.json').read_text())
    found=missing=separate=0
    with zipfile.ZipFile(E/'formal.zip') as z:
        names=set(z.namelist())
        require(len(names)==len(z.namelist()) and names==set(hashes),'archive inventory')
        for run in read(z.read('run_manifest_36.csv')):
            batch,rid=run['batch'],run['run_id']
            for target in read(z.read(f'{batch}/results/{rid}/targets.csv')):
                row=refs.pop((batch,rid,target['target_id']))
                photo=target['image_ref']
                require(row['image_ref']==photo and not row['verification_path'],rid)
                name=f'{batch}/{rid[0]}_runs/{rid}/images/{photo}'
                if row['status']=='unavailable':
                    require(name not in names and not row['compact_member'] and not row['full_member'] and not row['sha256'],name)
                    require(batch=='01_original' and rid.startswith('d_v4_'),name)
                    missing+=1
                else:
                    require(row['status']=='compact' and row['compact_member']==row['full_member']==name,name)
                    require(row['sha256']==hashes[name],name)
                    verify(z.read(name),row['sha256'],name)
                    found+=1
    rid=json.loads((E/'verification/summary.json').read_text())['run_id']
    for target in read((E/'verification/targets.csv').read_bytes()):
        row=refs.pop(('verification',rid,target['target_id']))
        photo=target['image_ref']
        require(row['image_ref']==photo and Path(photo).name==photo,photo)
        path=E/'verification/images'/photo
        require(row['verification_path']==path.relative_to(ROOT).as_posix(),path)
        require(row['status']=='verification' and not row['compact_member'] and not row['full_member'],path)
        verify(path.read_bytes(),row['sha256'],path)
        separate+=1
    require(not refs and found+missing==158 and separate==3,'index coverage')
    print(f'Formal registrations {found}/158 with verified photos, {missing} documented as unavailable.')
    print(f'Verification photos {separate}/3, excluded from formal results.')
if __name__=='__main__':main()
