from pathlib import Path
import numpy as np,trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_stationary_full'
m=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);m.apply_translation([9.876033782958984,3.7196600437164307,-1.6174602031707764]);target=np.array([12.885597527,14.369179242,.083475202]);bounds=[(11.55,14.55),(12.9,15.65),(-.12,.7)]
def clip(poly,k,v,above):
 result=[]
 for a,b in zip(poly,np.roll(poly,-1,axis=0)):
  ia=a[k]>=v if above else a[k]<=v;ib=b[k]>=v if above else b[k]<=v
  if ia:result.append(a)
  if ia!=ib:result.append(a+(b-a)*(v-a[k])/(b[k]-a[k]))
 return np.asarray(result)
tri=m.triangles;lo=tri.min(axis=1);hi=tri.max(axis=1);valid=np.ones(len(tri),bool)
for k,(low,high) in enumerate(bounds):valid&=(lo[:,k]<=high)&(hi[:,k]>=low)
t=tri[valid];norm=trimesh.triangles.normals(t)[0];wall=[];other=[];surfaces=[]
for face,normal in zip(t,norm):
 poly=face
 for k,(low,high) in enumerate(bounds):
  if not len(poly):break
  poly=clip(poly,k,low,True)
  if not len(poly):break
  poly=clip(poly,k,high,False)
 if len(poly)>=3:
  # Highlight only the coplanar near-vertical surface selected in the close-up.
  if abs(normal[1])>.995 and abs(poly[:,1].mean()-14.36)<.035:wall.append(poly)
  else:other.append(poly)
  surfaces.append(poly)
fig=plt.figure(figsize=(15,7));ax=fig.add_subplot(121,projection='3d');ax.add_collection3d(Poly3DCollection(other,facecolor='#92989e',edgecolor='none',alpha=.18));ax.add_collection3d(Poly3DCollection(wall,facecolor='#f39a24',edgecolor='none',alpha=.75));ax.scatter(*target,c='red',s=140,edgecolor='white',linewidth=1,depthshade=False);ax.text(*(target+np.array([.08,.02,.08])),'traced point',color='#9b0000',fontsize=10);ax.set(xlim=bounds[0],ylim=bounds[1],zlim=bounds[2],xlabel='world X (m)',ylabel='world Y (m)',zlabel='world Z (m)');ax.set_box_aspect((3,2.75,1.0));ax.view_init(elev=24,azim=-68);ax.set_title('3D: highlighted surface in surrounding field')
ax2=fig.add_subplot(122);img=plt.imread(str(root/'src/simulation/sentry_simulation/maps/rmuc_2027.pgm'));h,w=img.shape;ax2.imshow(img,cmap='gray',extent=(0,w*.05,0,h*.05),origin='upper',vmin=0,vmax=255);
for poly in wall:
 ax2.plot(poly[:,0],poly[:,1],color='#f39a24',lw=3,alpha=.9)
ax2.scatter(target[0],target[1],c='red',s=90,edgecolor='white',zorder=5);ax2.annotate('traced point',target[:2],xytext=(13.2,14.95),color='red',arrowprops=dict(arrowstyle='->',color='red'));ax2.set(xlim=(11,15),ylim=(12.5,16),xlabel='world X (m)',ylabel='world Y (m)',title='Top view: location on 2D map');ax2.set_aspect('equal');ax2.grid(alpha=.2)
fig.legend(handles=[Patch(color='#f39a24',alpha=.8,label='highlighted model surface'),Patch(color='#92989e',alpha=.35,label='surrounding model'),Line2D([0],[0],marker='o',color='w',markerfacecolor='red',markersize=9,label='traced LiDAR point')],loc='lower center',ncol=3);fig.suptitle('Orange surface in the full opening context',fontsize=15);fig.tight_layout(rect=(0,.08,1,.95));fig.savefig(out/'opening_surface_context.png',dpi=160);print('highlight faces',len(wall),'other',len(other))
