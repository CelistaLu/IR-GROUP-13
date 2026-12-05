"""Render Figure 3 from boards.csv. Requires Matplotlib and NumPy."""
import csv,sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from pathlib import Path
folder=Path(sys.argv[1])
with (folder/'boards.csv').open() as f:
    source={(r['scene'],r['policy'],r['sign'].split('_')[-1]):r for r in csv.DictReader(f)}
fig,axes=plt.subplots(1,2,figsize=(6.7,1.37))
fig.subplots_adjust(left=.155,right=.996,top=.63,bottom=.035,wspace=.10)
cmap=LinearSegmentedColormap.from_list('counts',['#F1F4F5','#A8CDD4','#295361'])
keys=[('loop','baseline'),('loop','proposed'),('blocked','baseline'),('blocked','proposed')]
for ix,(ax,cm) in enumerate(zip(axes,(10,25))):
    z=[[int(source[(sc,p,f'{i:02}')][f'within_{cm}cm']) for i in range(6)] for sc,p in keys]
    ax.imshow(z,cmap=cmap,vmin=0,vmax=6,aspect='auto')
    ax.set_title(f'Matches within {cm} cm',fontsize=10,pad=6,weight='bold')
    ax.set_xticks(range(6),['X00','X01','V02','V03','E04','E05'],fontsize=8.5)
    ax.xaxis.tick_top()
    ax.set_yticks(range(4),['Loop Base','Loop Prop.','Blocked Base','Blocked Prop.'] if not ix else ['']*4,fontsize=8.5)
    ax.tick_params(length=0)
    for spine in ax.spines.values():spine.set_visible(False)
    for j in range(1,6):ax.axvline(j-.5,color='white',lw=.8)
    for j in range(1,4):ax.axhline(j-.5,color='white',lw=2.5 if j==2 else .8)
    for i,row in enumerate(z):
        for j,v in enumerate(row):ax.text(j,i,str(v),ha='center',va='center',fontsize=9,color='white' if v>=5 else '#101A1C')
fig.savefig(folder/'figure3.png',dpi=300)
