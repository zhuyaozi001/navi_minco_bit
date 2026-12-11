import json
from pathlib import Path
import numpy as np,trimesh
root=Path(__file__).resolve().parents[2];out=root/'docs/ai_refactor_records/data/20261208_opening_coverage'
m=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False);tri=m.triangles+np.array([9.876033782958984,3.7196600437164307,-1.6174602031707764]);lo=tri.min(axis=1);hi=tri.max(axis=1)
for time in (25.,30.):
 p=out/f'red_aligned_{time:.1f}.json';data=json.loads(p.read_text())
 for c in data['red_cells']:
  for h in c['height']:
   for k in ('ground_z','ceiling_z'):
    if 'world_'+k not in h:continue
    w=np.array(h['world_'+k]);mask=np.all((lo<=w+.3)&(hi>=w-.3),axis=1);t=tri[mask];closest=trimesh.triangles.closest_point(t,np.tile(w,(len(t),1)));d=np.linalg.norm(closest-w,axis=1);i=np.argmin(d);normal=trimesh.triangles.normals(t[i:i+1])[0][0];h['geometry_'+k]={'nearest':closest[i].tolist(),'distance':float(d[i]),'normal':normal.tolist()}
 p.write_text(json.dumps(data,indent=2)+'\n')
 for c in data['red_cells']:
  if abs(c['x']-15.075)<.01 and 1.85<c['y']<2.14:
   h=c['height'][0];print(time,round(c['y'],3), 'floorworld',np.round(h.get('world_ground_z'),3),'floordist',round(h['geometry_ground_z']['distance'],3),'floorN',np.round(h['geometry_ground_z']['normal'],2),'ceilworld',np.round(h['world_ceiling_z'],3),'ceildist',round(h['geometry_ceiling_z']['distance'],3),'ceilN',np.round(h['geometry_ceiling_z']['normal'],2))
