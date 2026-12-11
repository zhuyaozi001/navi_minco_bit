"""Record bounded live sensor chain and synchronized ROG projection, no goal issued."""
import os,time,sqlite3,json,sys
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg
sys.path.insert(0,str(Path(__file__).parent))
import record_replay as rr
rr.X0, rr.X1, rr.Y0, rr.Y1 = -2.65, -1.45, -1.20, 0.05
from record_replay import Recorder

class Live(Recorder):
 def __init__(self,out):
  self.db=sqlite3.connect(out/'live.sqlite');self.db.execute('create table messages(topic text,stamp real,frame text,data blob)');self.count={};self.last={};self.nbytes=0
  super().__init__(out)
  for name,topic,typ in [('left_front','/sim/lidar/left/front/points',PointCloud2),('left_rear','/sim/lidar/left/rear/points',PointCloud2),('right_front','/sim/lidar/right/front/points',PointCloud2),('right_rear','/sim/lidar/right/rear/points',PointCloud2),('livox','/livox/lidar',CustomMsg),('registered','/cloud_registered_full',PointCloud2),('odom','/aft_mapped_to_init',Odometry),('truth','/sim/ground_truth/odom',Odometry)]:
   self.create_subscription(typ,topic,lambda m,n=name:self.save(n,m),qos_profile_sensor_data)
 def save(self,name,m):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;interval=.05 if name in ('odom','truth') else (0.0 if name in ('registered','livox') else .8)
  if stamp-self.last.get(name,-1e9)<interval:return
  self.last[name]=stamp;payload=serialize_message(m);self.nbytes+=len(payload);self.db.execute('insert into messages values(?,?,?,?)',(name,stamp,m.header.frame_id,payload));self.count[name]=self.count.get(name,0)+1
  if sum(self.count.values())%20==0:self.db.commit()
def main():
 out=Path(os.environ['CAPTURE_OUT']);out.mkdir(parents=True,exist_ok=True);rclpy.init();node=Live(out);start=time.monotonic()
 try:
  while time.monotonic()-start<14 and node.nbytes<180_000_000:rclpy.spin_once(node,timeout_sec=.05)
  node.db.commit();meta={'duration_wall_s':time.monotonic()-start,'bytes':node.nbytes,'counts':node.count,'projection_frames':len(node.completed),'region_camera_init':[-2.65,-1.45,-1.20,0.05],'goal_sent':False};(out/'capture_meta.json').write_text(json.dumps(meta,indent=2)+'\n');print(meta,flush=True)
 finally:node.output.close();node.db.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
