from pathlib import Path
import json,numpy as np,trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_stationary_full';pts=np.load(out/'scene_points_5_1.npy');r=json.loads((out/'intermediate_5_1.json').read_text());q=min(r,key=lambda x:np.linalg.norm(np.array(x['registered'])-[1.9020208,.5355148,-.0578494]));target=np.array(q['world']);m=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);tri=m.triangles+np.array([9.876033782958984,3.7196600437164307,-1.6174602031707764]);lo=tri.min(axis=1);hi=tri.max(axis=1);mask=(hi[:,0]>12.45)&(lo[:,0]<13.3)&(hi[:,1]>13.95)&(lo[:,1]<14.68)&(hi[:,2]>-.15)&(lo[:,2]<.45);tri=tri[mask];n=trimesh.triangles.normals(tri)[0];z=tri.mean(axis=1)[:,2];wall=tri[np.abs(n[:,2])<.2];floor=tri[(np.abs(n[:,2])>=.2)&(z<.08)];roof=tri[(np.abs(n[:,2])>=.2)&(z>=.08)]
fig=plt.figure(figsize=(16,7.5))
for i,(elev,az) in enumerate([(18,-67),(35,48)]):
 ax=fig.add_subplot(1,2,i+1,projection='3d');ax.add_collection3d(Poly3DCollection(floor,facecolor='#999da0',edgecolor='none',alpha=.22));ax.add_collection3d(Poly3DCollection(roof,facecolor='#c6c5be',edgecolor='none',alpha=.25));ax.add_collection3d(Poly3DCollection(wall,facecolor='#edac60',edgecolor='none',alpha=.35));ax.scatter(pts[:,0],pts[:,1],pts[:,2],s=7,c='#2475ad',alpha=.65,depthshade=False);ax.scatter(*target,s=150,c='#e01d1d',edgecolors='white',linewidth=1.0,depthshade=False);ax.text(*(target+np.array([.02,.02,.03])), 'traced return',color='#ba0000',fontsize=10);ax.set(xlim=(12.45,13.3),ylim=(13.95,14.68),zlim=(-.15,.45),xlabel='world X (m)',ylabel='world Y (m)',zlabel='world Z (m)');ax.set_box_aspect((.85,.73,.6));ax.view_init(elev=elev,azim=az);ax.set_title(('View 1' if i==0 else 'View 2'))
fig.legend(handles=[Patch(color='#999da0',alpha=.4,label='scene floor / inclined surface'),Patch(color='#c6c5be',alpha=.5,label='roof / elevated surfaces'),Patch(color='#edac60',alpha=.55,label='vertical surfaces'),Line2D([0],[0],marker='o',color='w',markerfacecolor='#2475ad',markersize=7,label='LiDAR points, t=5.100 s'),Line2D([0],[0],marker='o',color='w',markerfacecolor='#e01d1d',markersize=10,label='traced return')],loc='lower center',ncol=3);fig.suptitle('A opening: simulation mesh and actual LiDAR returns | stationary',fontsize=14);fig.tight_layout(rect=(0,.08,1,.95));fig.savefig(out/'gate_vertical_echo_3d.png',dpi=170)
print('points',len(pts),'triangles',len(tri),'target',target)
