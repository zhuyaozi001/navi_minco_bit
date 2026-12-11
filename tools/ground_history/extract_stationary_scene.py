import json,sqlite3
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
out=Path('docs/ai_refactor_records/data/20261208_stationary_full');db=sqlite3.connect(out/'live.sqlite')
def read(topic,t,typ):
 row=db.execute('select stamp,data from messages where topic=? order by abs(stamp-?) limit 1',(topic,t)).fetchone();return row[0],deserialize_message(row[1],typ)
t,liv=read('livox',5.1,CustomMsg);tt,gt=read('truth',t,Odometry);o=gt.pose.pose;q=o.orientation;rot=Rotation.from_quat([q.x,q.y,q.z,q.w]);p=np.array([(v.x,v.y,v.z) for v in liv.points]);world=rot.apply(p+np.array([0,-.2,.17]))+np.array([o.position.x,o.position.y,o.position.z]);sel=world[(world[:,0]>12.2)&(world[:,0]<13.55)&(world[:,1]>13.7)&(world[:,1]<14.9)&(world[:,2]>-.18)&(world[:,2]<.5)];np.save(out/'scene_points_5_1.npy',sel);print('stamp',t,tt,'points',len(sel))
