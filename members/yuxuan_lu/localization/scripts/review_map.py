from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np,json,math
from scipy.ndimage import binary_dilation,label,distance_transform_edt
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from PIL import Image
root=Path(__file__).resolve().parents[3]
a=root/'sheng_lin/simulation'; out=root/'yuxuan_lu/localization/docs'
world=E.parse(a/'config/underground_branch_signs.sdf.xacro')
step=.025; xs=np.arange(-4,4+step/2,step);ys=np.arange(-4,4+step/2,step);X,Y=np.meshgrid(xs,ys)
occ=np.zeros_like(X,dtype=bool)
fig,ax=plt.subplots(figsize=(9,9)); polys=[]
for m in world.findall('.//world/model'):
 if not m.attrib['name'].startswith('branch_wall'):continue
 x,y,z,r,p,yaw=map(float,m.findtext('pose').split());sx,sy,sz=map(float,m.findtext('link/collision/geometry/box/size').split())
 c,s=np.cos(yaw),np.sin(yaw)
 localx=c*(X-x)+s*(Y-y);localy=-s*(X-x)+c*(Y-y)
 occ |= (abs(localx)<=sx/2)&(abs(localy)<=sy/2)
 R=np.array([[c,-s],[s,c]]);v=np.array([[-sx/2,-sy/2],[sx/2,-sy/2],[sx/2,sy/2],[-sx/2,sy/2]])@R.T+[x,y]
 ax.add_patch(Polygon(v,facecolor='#334155'));polys.append(v.tolist())
clear=distance_transform_edt(~occ)*step
labels,n=label(clear>.22)
sx,sy=-2,0;start=(np.abs(ys-sy).argmin(),np.abs(xs-sx).argmin());reach=labels==labels[start]
if not labels[start]:raise RuntimeError('start in inflated wall')
ax.contourf(X,Y,reach,levels=[.5,1.5],colors=['#dbeafe'],alpha=.8)
ax.scatter([sx],[sy],c='#7c3aed',s=80,zorder=5);ax.text(sx+.1,sy-.25,'Start (-2, 0)')
records=json.loads((a/'config/underground_branch_signs.json').read_text());res=[]
for t in records:
 x,y,z=t['position'];yaw=t['yaw'];normal=np.array([np.cos(yaw),np.sin(yaw)])
 ax.scatter(x,y,c='#f97316',s=70,zorder=5);ax.annotate(t['class'],(x,y),xytext=(x-0.6,y+.4),fontsize=11)
 ax.arrow(x,y,normal[0]*.5,normal[1]*.5,width=.025,color='#ea580c',length_includes_head=True)
 # Conservative floorplan visibility candidates within 1.5m and in front of sign.
 candidates=np.argwhere(reach & (((X-x)**2+(Y-y)**2) < 1.5**2) & (((X-x)*normal[0]+(Y-y)*normal[1])>.25))
 visible=[]
 for iy,ix in candidates[::10]:
  # Ray ends just in front of board; board itself is excluded from wall occupancy.
  ts=np.linspace(0,1,100);rx=xs[ix]+ts*(x+normal[0]*.025-xs[ix]);ry=ys[iy]+ts*(y+normal[1]*.025-ys[iy])
  xi=np.rint((rx-xs[0])/step).astype(int);yi=np.rint((ry-ys[0])/step).astype(int)
  if not occ[yi,xi].any(): visible.append((float(xs[ix]),float(ys[iy])))
 res.append({'target':t['id'],'sampled_visible_approach_count':len(visible),'example':visible[0] if visible else None})
ax.set(xlim=(-4,4),ylim=(-4,4),xlabel='World x (m)',ylabel='World y (m)',title="A's submitted SDF: branching underground layout\nBlue = start-connected free space with 0.22 m clearance")
ax.set_aspect('equal');ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'map_review.png',dpi=150)
img=np.asarray(Image.open(a/'maps/underground_branch_v1.pgm'))
fig2,ax2=plt.subplots(figsize=(8,6));ax2.imshow(img,cmap='gray',vmin=0,vmax=255);ax2.set_title('Submitted saved occupancy grid (not runtime prior)');fig2.tight_layout();fig2.savefig(out/'saved_map_review.png',dpi=120)
report={'analysis':'static 2D raster approximation; not Gazebo/vision validation','grid_resolution_m':step,'clearance_radius_m':.22,'start_connected_area_m2':float(reach.sum()*step**2),'touches_external_boundary':bool(reach[0,:].any() or reach[-1,:].any() or reach[:,0].any() or reach[:,-1].any()),'wall_count':len(polys),'signs':res,'saved_pgm':{'shape':list(img.shape),'pixel_counts':{str(v):int((img==v).sum()) for v in np.unique(img)}}}
(out/'map_static_checks.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
