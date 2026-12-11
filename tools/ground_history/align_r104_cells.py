import sqlite3,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
p='/home/gwood/codex_artifacts/module_repair/random_route_candidates/runs/r104_no_continuity_120s_20261207/R104/bag/bag_0.db3';db=sqlite3.connect('file:'+p+'?mode=ro',uri=True);ids=dict(db.execute('select name,id from topics'));out=Path('docs/ai_refactor_records/data/20261208_opening_coverage')
def nearest(topic,t,dt):return db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by abs(timestamp-?) limit 1',(ids[topic],int((t-dt)*1e9),int((t+dt)*1e9),int(t*1e9))).fetchall()
def unpack(p,q):return np.array([p.x,p.y,p.z]),Rotation.from_quat([q.x,q.y,q.z,q.w])
for n in (25.,30.):
 data=json.loads((out/f'red_details_{n:.1f}.json').read_text());t=data['time']; gtrow=nearest('/sim/ground_truth/odom',t,.03)[0];gt=deserialize_message(gtrow[1],Odometry).pose.pose;tg,rg=unpack(gt.position,gt.orientation);tf=None
 for ts,blob in nearest('/tf',t,.03):
  for x in deserialize_message(blob,TFMessage).transforms:
   if x.header.frame_id=='map' and x.child_frame_id=='base_link':tf=(ts/1e9,x);break
  if tf:break
 if tf is None:raise RuntimeError('no base tf')
 tr=tf[1].transform;tm,rm=unpack(tr.translation,tr.rotation);conv=rg*rm.inv();offset=tg-conv.apply(tm)
 for c in data['red_cells']:
  for h in c['height']:
   for k in ('ground_z','ceiling_z'):
    if h[k] is not None:h['world_'+k]=(conv.apply([c['x'],c['y'],h[k]])+offset).tolist()
 data['align']={'gt_stamp':gtrow[0]/1e9,'tf_stamp':tf[0],'gt_base':tg.tolist(),'map_base':tm.tolist(),'world_from_map_translation':offset.tolist(),'world_from_map_quat_xyzw':conv.as_quat().tolist()}
 (out/f'red_aligned_{n:.1f}.json').write_text(json.dumps(data,indent=2)+'\n')
 print(n,data['align'])
