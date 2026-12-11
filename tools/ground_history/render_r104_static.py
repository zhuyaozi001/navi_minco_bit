from pathlib import Path
import json,numpy as np,trimesh,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_r104_stationary';rows=json.loads((out/'red_strip_rays.json').read_text());pts=np.array([r['world'] for r in rows if abs(r['stamp']-5.5)<.002]);mesh=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);mesh.apply_translation([9.876033782958984,3.7196600437164307,-1.6174602031707764]);bounds=[(14.75,15.35),(1.7,2.4),(-.08,.45)]
def clip(poly,k,v,above):
 result=[]
 for a,b in zip(poly,np.roll(poly,-1,axis=0)):
  ia=a[k]>=v if above else a[k]<=v;ib=b[k]>=v if above else b[k]<=v
  if ia:result.append(a)
  if ia!=ib:result.append(a+(b-a)*(v-a[k])/(b[k]-a[k]))
 return np.asarray(result)
t=mesh.triangles;lo=t.min(axis=1);hi=t.max(axis=1);sel=np.ones(len(t),bool)
for k,(l,h) in enumerate(bounds):sel&=(lo[:,k]<=h)&(hi[:,k]>=l)
t=t[sel];norm=trimesh.triangles.normals(t)[0];wall=[];other=[]
for face,n in zip(t,norm):
 poly=face
 for k,(l,h) in enumerate(bounds):
  if not len(poly):break
  poly=clip(poly,k,l,True)
  if not len(poly):break
  poly=clip(poly,k,h,False)
 if len(poly)>=3:
  (wall if abs(n[0])>.99 and abs(poly[:,0].mean()-15.10127)<.015 else other).append(poly)
fig=plt.figure(figsize=(14,6.6));ax=fig.add_subplot(121,projection='3d');ax.add_collection3d(Poly3DCollection(other,facecolor='#919599',alpha=.18,edgecolor='none'));ax.add_collection3d(Poly3DCollection(wall,facecolor='#eda13c',alpha=.45,edgecolor='none'));ax.scatter(*pts.T,c='#d51e32',s=32,depthshade=False);ax.set(xlim=bounds[0],ylim=bounds[1],zlim=bounds[2],xlabel='world X (m)',ylabel='world Y (m)',zlabel='world Z (m)');ax.set_box_aspect((.6,.7,.53));ax.view_init(18,-65);ax.set_title('R104: world-coordinate reconstruction, 5.5 s')
ax2=fig.add_subplot(122);ax2.scatter(pts[:,1],pts[:,2],c='#d51e32',s=25);ax2.set(xlim=(1.7,2.4),ylim=(-.08,.45),xlabel='world Y (m)',ylabel='world Z (m)',title='Matched returns across the opening');ax2.axhspan(-.07,-.04,color='#9ba1a5',alpha=.25);ax2.grid(alpha=.25);ax2.set_aspect('equal');fig.legend(handles=[Patch(color='#eda13c',alpha=.5,label='nearest vertical surface'),Patch(color='#919599',alpha=.3,label='other model surfaces'),Line2D([0],[0],marker='o',color='w',markerfacecolor='#d51e32',label='matched LiDAR points')],loc='lower center',ncol=3);fig.tight_layout(rect=(0,.09,1,1));fig.savefig(out/'r104_static_points.png',dpi=160);print('points',len(pts),'faces',len(wall))
