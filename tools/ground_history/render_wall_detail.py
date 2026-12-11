import numpy as np,trimesh,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from pathlib import Path
r=Path(__file__).resolve().parents[2];o=r/'docs/ai_refactor_records/data/20261208_stationary_full';m=trimesh.load(r/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);m.apply_translation([9.876033782958984,3.7196600437164307,-1.6174602031707764]);target=np.array([12.885597527,14.369179242,.083475202]);pts=np.load(o/'scene_points_5_1.npy');bounds=[(12.62,13.16),(14.18,14.53),(-.10,.33)]
def clip(poly,axis,limit,keep_above):
 result=[]
 for u,v in zip(poly,np.roll(poly,-1,axis=0)):
  iu=(u[axis]>=limit) if keep_above else (u[axis]<=limit);iv=(v[axis]>=limit) if keep_above else (v[axis]<=limit)
  if iu:result.append(u)
  if iu!=iv:result.append(u+(v-u)*(limit-u[axis])/(v[axis]-u[axis]))
 return np.asarray(result)
tri=m.triangles;lo=tri.min(axis=1);hi=tri.max(axis=1);mask=np.ones(len(tri),bool)
for k,(l,h) in enumerate(bounds):mask&=(lo[:,k]<=h)&(hi[:,k]>=l)
t=tri[mask];n=trimesh.triangles.normals(t)[0];wall=[];other=[]
for face,normal in zip(t,n):
 poly=face
 for k,(l,h) in enumerate(bounds):
  if len(poly)==0:break
  poly=clip(poly,k,l,True)
  if len(poly)==0:break
  poly=clip(poly,k,h,False)
 if len(poly)>=3:
  if abs(normal[1])>.95 and abs(poly[:,1].mean()-14.36)<.035:wall.append(poly)
  else:other.append(poly)
fig=plt.figure(figsize=(14,7));ax=fig.add_subplot(121,projection='3d');ax.add_collection3d(Poly3DCollection(other,facecolor='#92989b',edgecolor='none',alpha=.1));ax.add_collection3d(Poly3DCollection(wall,facecolor='#f2a442',edgecolor='none',alpha=.55));sel=np.ones(len(pts),bool)
for k,(l,h) in enumerate(bounds):sel&=(pts[:,k]>=l)&(pts[:,k]<=h)
ax.scatter(*pts[sel].T,s=8,c='#2986b5',alpha=.55,depthshade=False);ax.scatter(*target,s=150,c='red',edgecolor='white',depthshade=False);ax.set(xlim=bounds[0],ylim=bounds[1],zlim=bounds[2],xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)');ax.set_box_aspect((.54,.35,.43));ax.view_init(18,-65);ax.set_title('3D scene: highlighted surface')
ax2=fig.add_subplot(122);segments=trimesh.intersections.mesh_plane(m,[1,0,0],[target[0],0,0]);nseg=0
for seg in segments:
 yz=seg[:,1:];
 if yz[:,0].min()<=bounds[1][1] and yz[:,0].max()>=bounds[1][0] and yz[:,1].min()<=bounds[2][1] and yz[:,1].max()>=bounds[2][0]:
  highlight=abs(yz[:,0].mean()-14.36)<.02 and abs(yz[1,0]-yz[0,0])<.02;ax2.plot(yz[:,0],yz[:,1],c='#ea9325' if highlight else '#888',lw=4 if highlight else 1.5,alpha=.9);nseg+=1
ax2.scatter(target[1],target[2],s=100,c='red',zorder=5);ax2.annotate('traced return',xy=target[1:],xytext=(14.405,.13),arrowprops=dict(arrowstyle='->',color='red'),color='red');ax2.set(xlim=bounds[1],ylim=bounds[2],xlabel='world Y (m)',ylabel='world Z (m)',title='Cross-section at X = 12.886 m');ax2.grid(alpha=.25);ax2.set_aspect('equal');fig.legend(handles=[Patch(color='#f2a442',alpha=.65,label='nearest vertical surface'),Patch(color='#92989b',alpha=.3,label='other model surfaces'),Line2D([0],[0],marker='o',color='w',markerfacecolor='#2986b5',label='LiDAR points'),Line2D([0],[0],marker='o',color='w',markerfacecolor='red',label='traced point')],loc='lower center',ncol=4);fig.tight_layout(rect=(0,.1,1,1));fig.savefig(o/'wall_detail_3d_section.png',dpi=170);print('wall patches',len(wall),'segments',nseg)
