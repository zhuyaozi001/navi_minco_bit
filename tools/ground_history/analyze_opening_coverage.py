import json
from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Patch
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_opening_coverage'
mesh=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False)
tri=mesh.triangles+np.array([9.876033782958984,3.7196600437164307,-1.6174602031707764]);t=tri[(tri[:,:,0].min(axis=1)<15.5)&(tri[:,:,0].max(axis=1)>14.6)&(tri[:,:,1].min(axis=1)<2.5)&(tri[:,:,1].max(axis=1)>1.6)]
a=t[:,0];b=t[:,1];tri_c=t[:,2];v0=b[:,:2]-a[:,:2];v1=tri_c[:,:2]-a[:,:2];den=v0[:,0]*v1[:,1]-v1[:,0]*v0[:,1];okden=abs(den)>1e-12;den=np.where(okden,den,1)
def hits(x,y):
 q=np.array([x,y])-a[:,:2];u=(q[:,0]*v1[:,1]-q[:,1]*v1[:,0])/den;v=(v0[:,0]*q[:,1]-v0[:,1]*q[:,0])/den;ok=okden&(u>=-1e-8)&(v>=-1e-8)&(u+v<=1+1e-8);z=a[:,2]+u*(b[:,2]-a[:,2])+v*(tri_c[:,2]-a[:,2]);return sorted(set(round(float(k),4) for k in z[ok] if -.3<k<.5))
fig,axs=plt.subplots(1,3,figsize=(13,4),sharex=True,sharey=True);results=[]
colors={0:'#a5a5a5',33:'#fff',66:'#d6f0d4',100:'#df4848'}
for ax,time in zip(axs,[25.,28.5,30.]):
 snap=json.loads((out/f'snapshot_{time:.1f}.json').read_text());cells=snap['cells'];inside=[]
 for c in cells:
  z=hits(c['x'],c['y']); floor=[v for v in z if -.12<=v<=-.02];roof=[v for v in z if .15<=v<=.25];
  c['opening_candidate']=bool(floor and roof and .23<=min(roof)-max(floor)<=.28)
  if c['opening_candidate']:inside.append(c)
  ax.add_patch(Rectangle((c['x']-.025,c['y']-.025),.05,.05,facecolor=colors.get(c['type'],'#bbb'),edgecolor='#dedede',linewidth=.2))
  if c['opening_candidate']:ax.add_patch(Rectangle((c['x']-.025,c['y']-.025),.05,.05,facecolor='none',edgecolor='#3469db',linewidth=.5))
 counts={str(v):sum(c['type']==v for c in inside) for v in [0,33,66,100]};results.append({'time_s':time,'mesh_candidates':len(inside),'type_counts':counts,'red_xy':[[round(c['x'],3),round(c['y'],3)] for c in inside if c['type']==100]});ax.set_title(f'{time:g} s | opening red: {counts["100"]}/{len(inside)}');ax.set_aspect('equal');ax.set_xlim(14.7,15.4);ax.set_ylim(1.7,2.4);ax.grid(alpha=.2);ax.set_xlabel('map X (m)')
axs[0].set_ylabel('map Y (m)');fig.legend(handles=[Patch(facecolor='#df4848',label='ROG occupied'),Patch(facecolor='#d6f0d4',label='ROG passable'),Patch(facecolor='white',edgecolor='gray',label='ROG free'),Patch(facecolor='#a5a5a5',label='ROG unknown'),Patch(facecolor='white',edgecolor='#3469db',label='mesh opening candidate')],loc='lower center',ncol=5);fig.suptitle('R104: opening candidate region vs ROG classification (map and truth not aligned)');fig.tight_layout(rect=(0,.08,1,.94));fig.savefig(out/'r104_coverage.png',dpi=150);(out/'coverage_summary.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
