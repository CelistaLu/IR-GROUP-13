"""Offline asset build; read only known class artwork, never scene instances."""
from pathlib import Path
import xml.etree.ElementTree as E
import hashlib,json,cv2,numpy as np

def main():
    root=Path(__file__).resolve().parent.parent
    assets=root/'vision/assets'
    assets.mkdir(parents=True,exist_ok=True)
    manifest={'board_size_m':[0.48,0.32],'canonical_size_px':[192,128],
              'source':'Known sign artwork only; no instance positions.','meshes':{}}
    for label in ('EXIT','VALVE','ELECTRIC'):
        p=root/'models/inspection_signs/meshes'/(label+'.dae')
        a=E.parse(p).getroot().find('.//{*}float_array')
        vertices=np.fromstring(a.text,sep=' ').reshape(-1,3)
        mask=np.zeros((128,192),np.uint8)
        uv=np.column_stack(((vertices[:,1]/.48+.5)*191,(.5-vertices[:,2]/.32)*127))
        for tri in uv.reshape(-1,3,2):
            cv2.fillConvexPoly(mask,np.rint(tri).astype(np.int32),255)
        if not cv2.imwrite(str(assets/(label+'.png')),mask):
            raise RuntimeError('Cannot write template')
        manifest['meshes'][label]={'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'vertices':len(vertices)}
    (assets/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('Baked three artwork masks')

if __name__=='__main__':
    main()
