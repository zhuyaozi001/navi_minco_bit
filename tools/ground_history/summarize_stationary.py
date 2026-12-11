import json,sqlite3,collections
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
out=Path('docs/ai_refactor_records/data/20261208_stationary_gate');db=sqlite3.connect(out/'live.sqlite');poses={}
for topic in ('truth','odom'):
 arr=[]
 for t,b in db.execute('select stamp,data from messages where topic=? order by stamp',(topic,)):
  p=deserialize_message(b,Odometry).pose.pose;q=p.orientation;arr.append([t,p.position.x,p.position.y,p.position.z,*Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz',degrees=True)])
 poses[topic]=np.array(arr)
frames=[json.loads(s) for s in (out/'history.jsonl').open() if '"type": "projection"' in s]
result={'projection_frames':len(frames),'start_sim':frames[0]['stamp'],'end_sim':frames[-1]['stamp']}
for topic,a in poses.items():
 a=a[(a[:,0]>=frames[0]['stamp'])&(a[:,0]<=frames[-1]['stamp'])];delta=a[:,1:4]-a[0,1:4];result[topic]={'count':len(a),'first_stamp':float(a[0,0]),'last_stamp':float(a[-1,0]),'max_xy_displacement_m':float(np.max(np.linalg.norm(delta[:,:2],axis=1))),'end_xy_displacement_m':float(np.linalg.norm(delta[-1,:2])),'max_z_change_m':float(np.max(np.abs(delta[:,2]))),'max_angle_change_deg':np.max(np.abs(a[:,4:7]-a[0,4:7]),axis=0).tolist()}
result['cells']={}
for xy in [(1.975,.325),(1.925,.525),(1.975,.525)]:
 rows=[]
 for f in frames:
  cell=next((c for c in f['cells'] if (c['x'],c['y'])==xy),None)
  if cell:rows.append((f['stamp'],cell))
 counts=collections.Counter((c['grid'],c['reason']) for _,c in rows);changes=[]
 for t,c in rows:
  state=(c['grid'],c['reason'],round(c.get('ground_z') or 0,3),round(c.get('ceiling_z') or 0,3),c.get('body_occupied'))
  if not changes or changes[-1]['state']!=state:changes.append({'t':round(t,3),'state':state})
 result['cells'][str(xy)]={'frames':len(rows),'type_reason_counts':{f'{k[0]}:{k[1]}':v for k,v in counts.items()},'changes':changes}
(out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='cells'},indent=2));
for xy,v in result['cells'].items():print(xy,v['type_reason_counts'],'changes:',v['changes'][:12])
