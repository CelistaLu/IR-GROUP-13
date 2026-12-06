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
    receipt={}
    for r in read((E/'notes/D_collection_receipt.csv').read_bytes()):
        k=(r['run_id'],r['target_id'],r['image_ref'])
        require(k not in receipt and r['status']=='found', k)
        name=f"01_original/d_runs/{r['run_id']}/images/{r['image_ref']}"
        require(name not in hashes, name)
        hashes[name]=receipt[k]=r['sha256']
    require(len(receipt)==45,'supplement count')
    found=separate=0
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
                if row['status']=='supplement':
                    require(batch=='01_original' and rid.startswith('d_v4_') and not row['full_member'],name)
                    require(receipt.pop((rid,target['target_id'],photo))==row['sha256'],name)
                else:
                    require(row['status']=='compact' and row['full_member']==name,name)
                require(row['compact_member']==name and row['sha256']==hashes[name],name)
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
    require(not refs and not receipt and found==158 and separate==3,'index coverage')
    print(f'Formal registrations {found}/158 with verified photos, including 45 checked against the collection receipt.')
    print(f'Verification photos {separate}/3, excluded from formal results.')
if __name__=='__main__':main()
