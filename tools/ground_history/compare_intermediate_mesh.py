import json
from pathlib import Path
import numpy as np
import trimesh
r=Path(__file__).resolve().parents[2];p=r/'docs/ai_refactor_records/data/20261208_lowpoint_aligned/intermediate_matches.json'; data=json.loads(p.read_text())
m=trimesh.load(r/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False)
tri=m.triangles+np.array([9.876033782958984,3.7196600437164307,-1.6174602031707764]);lo=tri.min(axis=1);hi=tri.max(axis=1)
for q in data:
 point=np.array(q['world']);mask=np.all((lo<=point+.15)&(hi>=point-.15),axis=1); t=tri[mask]
 if len(t):
  closest=trimesh.triangles.closest_point(t,np.tile(point,(len(t),1))); d=np.linalg.norm(closest-point,axis=1);i=np.argmin(d);q['mesh_distance_m']=float(d[i]);q['mesh_nearest']=closest[i].tolist(); q['mesh_normal']=trimesh.triangles.normals(t[i:i+1])[0][0].tolist()
 else:q['mesh_distance_m']=None;q['mesh_nearest']=None
p.write_text(json.dumps(data,indent=2)+'\n')
