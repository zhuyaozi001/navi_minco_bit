from pathlib import Path
import json,numpy as np,trimesh,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_r104_stationary';m=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);m.apply_translation([9.876033782958984,3.7196600437164307,-1.6174602031707764]);t=m.triangles;n=m.face_normals;bounds=[(13.9,16.3),(1.1,3.0),(-.13,.65)]
def clip(poly,k,v,above):
 res=[]
 for a,b in zip(poly,np.roll(poly,-1,axis=0)):
  ia=a[k]>=v if above else a[k]<=v;ib=b[k]>=v if above else b[k]<=v
  if ia:res.append(a)
  if ia!=ib:res.append(a+(b-a)*(v-a[k])/(b[k]-a[k]))
 return np.asarray(res)
lo=t.min(axis=1);hi=t.max(axis=1);sel=np.ones(len(t),bool)
for k,(lo_,hi_) in enumerate(bounds):sel&=(lo[:,k]<=hi_)&(hi[:,k]>=lo_)
wall=[];other=[]
for tri,normal in zip(t[sel],n[sel]):
 poly=tri
 for k,(lo_,hi_) in enumerate(bounds):
  if not len(poly):break
  poly=clip(poly,k,lo_,True)
  if not len(poly):break
  poly=clip(poly,k,hi_,False)
 if len(poly)>=3:
  is_target=abs(normal[0])>.99 and abs(tri[:,0].mean()-15.10127)<.005 and tri[:,1].min()<2.6 and tri[:,1].max()>1.45 and tri[:,2].max()>.18 and tri[:,2].min()<.38
  (wall if is_target else other).append(poly)
r=json.loads((out/'red_strip_rays.json').read_text());pts=np.asarray([q['world'] for q in r if abs(q['stamp']-5.5)<.001]);fig=plt.figure(figsize=(15.5,7))
for i,angles in enumerate([(24,-55),(25,125)]):
 ax=fig.add_subplot(1,2,i+1,projection='3d');ax.add_collection3d(Poly3DCollection(other,facecolor='#879099',edgecolor='none',alpha=.18));ax.add_collection3d(Poly3DCollection(wall,facecolor='#ed941e',edgecolor='#c5750b',linewidth=.2,alpha=.8));ax.scatter(*pts.T,color='#d91c31',s=42,depthshade=False);ax.set(xlim=bounds[0],ylim=bounds[1],zlim=bounds[2],xlabel='world X (m)',ylabel='world Y (m)',zlabel='world Z (m)');ax.set_box_aspect((2.4,1.9,.78));ax.view_init(elev=angles[0],azim=angles[1]);ax.set_title('View '+str(i+1))
fig.legend(handles=[Patch(color='#ed941e',alpha=.8,label='surface traced in R104'),Patch(color='#879099',alpha=.3,label='surrounding opening / field mesh'),Line2D([0],[0],marker='o',color='w',markerfacecolor='#d91c31',markersize=8,label='5.5 s LiDAR points')],loc='lower center',ncol=3);fig.suptitle('R104 opening: traced surface shown in full local geometry',fontsize=15);fig.tight_layout(rect=(0,.08,1,.95));fig.savefig(out/'r104_opening_full_surface.png',dpi=170);print('target',len(wall),'other',len(other),'points',len(pts))
