"""Compare recorded projection cells with vertical intersections of simulation mesh."""
import json
from pathlib import Path
import numpy as np
import trimesh

root=Path(__file__).resolve().parents[2]
out=root/'docs/ai_refactor_records/data/20261208_clearance_cause'
rows=[json.loads(x) for x in (out/'history.jsonl').open()]
frames=[r for r in rows if r['type']=='projection']
raw=[r for r in rows if r['type']=='raw']
mesh=trimesh.load(root/'src/simulation/sentry_simulation/resource/models/rmuc_2027/meshes/rmuc_2027.stl',process=False)
tri=mesh.triangles + np.array([9.876033782958984,3.7196600437164307,-1.6174602031707764])
t=tri[(tri[:,:,0].min(axis=1)<13.4)&(tri[:,:,0].max(axis=1)>12.5)&(tri[:,:,1].min(axis=1)<14.7)&(tri[:,:,1].max(axis=1)>13.8)]
def hits(x,y):
    a=t[:,0]; b=t[:,1]; c=t[:,2]; v0=b[:,:2]-a[:,:2];v1=c[:,:2]-a[:,:2]; q=np.array([x,y])-a[:,:2]
    d=v0[:,0]*v1[:,1]-v1[:,0]*v0[:,1]; valid=np.abs(d)>1e-12; d=np.where(valid,d,1)
    u=(q[:,0]*v1[:,1]-q[:,1]*v1[:,0])/d;v=(v0[:,0]*q[:,1]-v0[:,1]*q[:,0])/d
    ok=valid&(u>=-1e-8)&(v>=-1e-8)&(u+v<=1+1e-8)
    z=a[:,2]+u*(b[:,2]-a[:,2])+v*(c[:,2]-a[:,2]);return sorted(set(round(float(h),4) for h in z[ok] if -.5<h<.8))
result=[]
for f in frames:
 for c in f['cells']:
  if c['grid']!=100 or c['reason']!=5 or c.get('ground_z') is None or c.get('ceiling_z') is None: continue
  x,y=c['x']+11,c['y']+13.8
  nearest=min(raw,key=lambda r:abs(r['stamp']-f['stamp'])) if raw else None
  pts=[] if not nearest else [round(p[2],3) for p in nearest['points'] if abs(p[0]-c['x'])<.0249 and abs(p[1]-c['y'])<.0249]
  result.append({'stamp':f['stamp'],'local_xy':[c['x'],c['y']],'map_xy':[round(x,3),round(y,3)],'ground':round(c['ground_z'],3),'ceiling':round(c['ceiling_z'],3),'clearance':round(c['vertical_clearance'],3),'body_occupied':int(c['body_occupied']),'mesh_hits':hits(x,y),'raw_nearest_dt':round(nearest['stamp']-f['stamp'],3) if nearest else None,'raw_nearest_z':sorted(pts)})
(out/'mesh_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
print('matching frames',len(frames),'red clearance samples',len(result),'cells',len({tuple(r['local_xy']) for r in result}))
for r in result[:18]: print(r)
