import sqlite3, numpy as np
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'fireline_filter'))
from replay_input import cloud_array
p=Path(__file__).resolve().parents[2]/'docs/ai_refactor_records/data/20261208_lowpoint_aligned/sensor_chain.sqlite'
db=sqlite3.connect(f'file:{p}?mode=ro',uri=True)
for name in ('registered','livox','left_front','left_rear','right_front','right_rear','odom'):
 print(name,db.execute('select count(*),min(stamp),max(stamp) from messages where topic=?',(name,)).fetchone())
for t,blob in db.execute("select stamp,data from messages where topic='registered' order by stamp"):
 if t < 1.09: continue
 msg=deserialize_message(blob,PointCloud2);pcl=cloud_array(msg); mask=(pcl['x']>1.8)&(pcl['x']<2.05)&(pcl['y']>.45)&(pcl['y']<.65)&(pcl['z']<-.14); subset=pcl[mask]
 if len(subset)<3: continue
 print('registered time',t,'count',len(subset),'xyz',[(round(float(x['x']),4),round(float(x['y']),4),round(float(x['z']),4)) for x in subset[:12]])
 target=np.column_stack((subset['x'],subset['y'],subset['z']))
 ot,ob=db.execute("select stamp,data from messages where topic='odom' order by abs(stamp-?) limit 1",(t,)).fetchone();odom=deserialize_message(ob,Odometry);o=odom.pose.pose;pos=np.array([o.position.x,o.position.y,o.position.z]);q=o.orientation;rot=Rotation.from_quat([q.x,q.y,q.z,q.w]);print('odom',ot,'dt',ot-t,'pos',pos,'quat',[q.x,q.y,q.z,q.w])
 lt,lb=db.execute("select stamp,data from messages where topic='livox' order by abs(stamp-?) limit 1",(t,)).fetchone();liv=deserialize_message(lb,CustomMsg);raw=np.array([(a.x,a.y,a.z) for a in liv.points]); mapped=rot.apply(raw)+pos;dist,ids=cKDTree(mapped).query(target,k=1);print('livox',lt,'dt',lt-t,'points',len(raw),'nearest reg/mapped/raw/distance:')
 for i in range(min(12,len(target))):print(target[i].round(4).tolist(),mapped[ids[i]].round(4).tolist(),raw[ids[i]].round(4).tolist(),round(float(dist[i]),4))
 break
for side,front,rear,trans,roll in [('left','left_front','left_rear',[-.0496,.352530918687,.025034550672437105],-.5835987756),('right','right_front','right_rear',[-.0496,.047469081313,.025034550672437105],.5835987756)]:
 inv=Rotation.from_euler('xyz',[roll,0,0]).inv(); pred=inv.apply(raw[ids[:min(3,len(target))]]-np.array(trans))
 for topic,flip in [(front,False),(rear,True)]:
  st,blob=db.execute('select stamp,data from messages where topic=? order by abs(stamp-?) limit 1',(topic,lt)).fetchone();msg=deserialize_message(blob,PointCloud2);v=cloud_array(msg);pts=np.column_stack((v['x'],v['y'],v['z']));pts=pts[np.isfinite(pts).all(axis=1)];query=pred.copy()
  if flip:query[:,:2]*=-1
  d,ix=cKDTree(pts).query(query)
  print('sensor',topic,'stamp',st,'dt',round(st-lt,3),'nearest:',[(float(round(d[i],5)),pts[ix[i]].round(4).tolist()) for i in range(len(d))])
truth_t,blob=db.execute("select stamp,data from messages where topic='truth' order by abs(stamp-?) limit 1",(lt,)).fetchone()
truth=deserialize_message(blob,Odometry);b=truth.pose.pose; bpos=np.array([b.position.x,b.position.y,b.position.z]);bq=b.orientation;brot=Rotation.from_quat([bq.x,bq.y,bq.z,bq.w]);print('truth',truth_t,'dt',truth_t-lt,'frame',truth.header.frame_id,'child',truth.child_frame_id,'position',bpos.tolist(),'quat',[bq.x,bq.y,bq.z,bq.w])
# Native front sensor to world using the model's actual base-to-sensor transform.
srot=Rotation.from_euler('xyz',[-.5835987756,0,0]);offset=np.array([-.0496,.136,.17])+srot.apply([0,0,.03]); sensor_local=srot.inv().apply(raw[ids[0]]-np.array([-.0496,.352530918687,.025034550672437105])); world=bpos+brot.apply(offset+srot.apply(sensor_local)); print('first_raw_sensor',sensor_local.tolist(),'world_estimate',world.tolist(),'registered_static_map_estimate',(target[0]+[11,13.8,0]).tolist())
import json
records=[]
for i in range(len(target)):
 if dist[i]>.01:continue
 common=raw[ids[i]]; native=srot.inv().apply(common-np.array([-.0496,.352530918687,.025034550672437105])); actual=bpos+brot.apply(offset+srot.apply(native)); mapped_static=target[i]+[11,13.8,0]
 records.append({'registered':target[i].tolist(),'lidar_common':common.tolist(),'native_left_front':native.tolist(),'world_from_truth':actual.tolist(),'registered_with_static_map':mapped_static.tolist(),'lidar_match_m':float(dist[i])})
out=Path(__file__).resolve().parents[2]/'docs/ai_refactor_records/data/20261208_lowpoint_aligned/point_matches.json'
out.write_text(json.dumps({'registered_stamp':t,'sensor_stamp':lt,'truth_stamp':truth_t,'truth_frame':truth.header.frame_id,'truth_child':truth.child_frame_id,'truth_position':bpos.tolist(),'matches':records},indent=2)+'\n')
