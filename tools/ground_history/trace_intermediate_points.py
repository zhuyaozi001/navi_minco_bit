"""Trace registered intermediate-height points to recorded sensor rays and simulation world."""
import json,sqlite3,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'fireline_filter'))
from replay_input import cloud_array
root=Path(__file__).resolve().parents[2]; directory=root/'docs/ai_refactor_records/data/20261208_lowpoint_aligned'
db=sqlite3.connect(f'file:{directory}/sensor_chain.sqlite?mode=ro',uri=True)
rows=db.execute("select stamp,data from messages where topic='registered' order by stamp").fetchall()
result=[]
for stamp,blob in rows:
 native=db.execute("select stamp from messages where topic='left_front' order by abs(stamp-?) limit 1",(stamp,)).fetchone()
 if not native or abs(native[0]-stamp)>.001: continue
 def fetch(name, typ):
  row=db.execute('select stamp,data from messages where topic=? order by abs(stamp-?) limit 1',(name,stamp)).fetchone()
  return row[0],deserialize_message(row[1],typ)
 _,msg=fetch('registered',PointCloud2); arr=cloud_array(msg)
 mask=(arr['x']>1.75)&(arr['x']<2.2)&(arr['y']>.35)&(arr['y']<.7)&(arr['z']>-.14)&(arr['z']<.13)
 arr=arr[mask]
 if not len(arr):continue
 target=np.unique(np.column_stack((arr['x'],arr['y'],arr['z'])),axis=0)
 lt,liv=fetch('livox',CustomMsg);ot,odom=fetch('odom',Odometry);tt,truth=fetch('truth',Odometry)
 if abs(lt-stamp)>.001 or abs(ot-stamp)>.03 or abs(tt-stamp)>.05:continue
 op=odom.pose.pose;oq=op.orientation; rot=Rotation.from_quat([oq.x,oq.y,oq.z,oq.w]);pos=np.array([op.position.x,op.position.y,op.position.z])
 raw=np.array([(p.x,p.y,p.z) for p in liv.points]); mapped=rot.apply(raw)+pos;d,ids=cKDTree(mapped).query(target)
 bp=truth.pose.pose;bq=bp.orientation;br=Rotation.from_quat([bq.x,bq.y,bq.z,bq.w]);base=np.array([bp.position.x,bp.position.y,bp.position.z])
 candidates=raw[ids]; world=br.apply(candidates+np.array([0,-.2,.17]))+base
 sources=[]
 for side,trans,angle in [('left',[-.0496,.352530918687,.025034550672437105],-.5835987756),('right',[-.0496,.047469081313,.025034550672437105],.5835987756)]:
  query=Rotation.from_euler('x',angle).inv().apply(candidates-np.array(trans))
  for face in ('front','rear'):
   st,cloud=fetch(side+'_'+face,PointCloud2)
   if abs(st-stamp)>.001:continue
   p=cloud_array(cloud); xyz=np.column_stack((p['x'],p['y'],p['z']));xyz=xyz[np.isfinite(xyz).all(axis=1)];q=query.copy()
   if face=='rear':q[:,:2]*=-1
   sd,indices=cKDTree(xyz).query(q);sources.append((side+'_'+face,sd,xyz[indices]))
 for i in range(len(target)):
  if d[i]>.015:continue
  src=min(sources,key=lambda s:s[1][i]) if sources else None
  if src is None or src[1][i]>.001:continue
  result.append({'stamp':stamp,'truth_stamp':tt,'registered':target[i].tolist(),'livox':candidates[i].tolist(),'registered_match_m':float(d[i]),'source':src[0],'sensor_match_m':float(src[1][i]),'native':src[2][i].tolist(),'world':world[i].tolist()})
(directory/'intermediate_matches.json').write_text(json.dumps(result,indent=2)+'\n')
print('matched',len(result),'timestamps',len(set(r['stamp'] for r in result)))
