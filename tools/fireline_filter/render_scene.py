import json, math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import trimesh
P=Path(__file__).resolve().parents[2]
D=P/'docs/ai_refactor_records/data/20261207_fireline_projection_candidate_v2/projection_2'
O=P/'docs/ai_refactor_records/data/20261207_fireline_filter_live'
m=json.loads((D/'metadata.json').read_text());grid=np.load(D/'grid.npy').reshape(m['height'],m['width']);pts=np.load(D/'raw_occupied.npy').astype(float);pts[:,:2]+=[11,13.8]
cx,cy=12.9679,14.1371;ang=.5344;c,s=math.cos(ang),math.sin(ang)
mesh=trimesh.load(P/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);mesh.apply_translation([9.876033782958984,3.7196600437164307,-1.6174602031707764]);tri=mesh.triangles; centers=tri.mean(axis=1);sel=(abs(centers[:,0]-cx)<1.1)&(abs(centers[:,1]-cy)<1.1)&(centers[:,2]>-.3)&(centers[:,2]<.6);tri=tri[sel]
fig=plt.figure(figsize=(15,7));ax=fig.add_subplot(121,projection='3d');ax2=fig.add_subplot(122);ax.add_collection3d(Poly3DCollection(tri,facecolors='#a5a9ad',edgecolors='none',alpha=.13))
roi=(abs(pts[:,0]-cx)<.9)&(abs(pts[:,1]-cy)<.9)&(pts[:,2]>-.3)&(pts[:,2]<.55);q=pts[roi];ax.scatter(q[:,0],q[:,1],q[:,2],s=8,c='#356cbb',alpha=.65,label='raw occupied voxels')
xy=[]
for j,i in np.argwhere(grid==100):
 x=m['origin'][0]+(i+.5)*m['resolution']+11;y=m['origin'][1]+(j+.5)*m['resolution']+13.8;dx=x-cx;dy=y-cy
 if abs(c*dx+s*dy)<=.15 and abs(-s*dx+c*dy)<=.4:xy.append([x,y])
xy=np.asarray(xy).reshape(-1,2)
if len(xy):ax.scatter(xy[:,0],xy[:,1],np.full(len(xy),-.28),s=65,c='red',marker='x',label='2D occupied columns')
rect=np.array([[cx+c*x-s*y,cy+s*x+c*y] for x,y in [(-.15,-.4),(.15,-.4),(.15,.4),(-.15,.4)]])
for z in [.15,.4]:
 q=np.vstack([rect,rect[0]]);ax.plot(q[:,0],q[:,1],np.full(5,z),color='orange',lw=2)
for x,y in rect:ax.plot([x,x],[y,y],[.15,.4],color='orange',lw=2)
ax.set(xlabel='map X (m)',ylabel='map Y (m)',zlabel='Z (m)',xlim=(cx-.8,cx+.8),ylim=(cy-.8,cy+.8),zlim=(-.3,.6));ax.view_init(23,-55);ax.set_title(f'A gate: mesh + occupied voxels + crop (t={m["stamp"]:.3f}s)');ax.legend(fontsize=8)
ax2.add_patch(plt.Polygon(rect,fill=False,color='orange',lw=2,label='filter area'));ax2.scatter(pts[roi,0],pts[roi,1],s=7,c='#356cbb',alpha=.3,label='3D occupied xy');
if len(xy):ax2.scatter(xy[:,0],xy[:,1],c='red',marker='x',s=75,label=f'2D occupied: {len(xy)}')
ax2.set_aspect('equal');ax2.set_xlim(cx-.8,cx+.8);ax2.set_ylim(cy-.8,cy+.8);ax2.grid(alpha=.3);ax2.set(xlabel='map X (m)',ylabel='map Y (m)',title='Top view (2D occupied cells)');ax2.legend(fontsize=8)
fig.suptitle('Filter box: orange; scene mesh: translucent; voxel Z subject to localization error',fontsize=10);fig.tight_layout();O.mkdir(exist_ok=True,parents=True);fig.savefig(O/'a_gate_scene.png',dpi=160);(O/'a_gate_scene.json').write_text(json.dumps({'capture':str(D),'stamp':m['stamp'],'occupied_xy':xy.tolist(),'mesh_triangles':len(tri),'roi_voxels':len(q)},indent=2));print('occupied',len(xy),'scene triangles',len(tri),'file',O/'a_gate_scene.png')
