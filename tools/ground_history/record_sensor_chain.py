"""Stream a bounded, timestamped sample of raw sensor and LIO messages to disk."""
import os, sqlite3, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg

class Recorder(Node):
    def __init__(self,db):
        super().__init__('gate_sensor_chain_recorder')
        self.db=db; self.last={}; self.counts={}; self.nbytes=0
        for name,topic,typ in [
          ('left_front','/sim/lidar/left/front/points',PointCloud2),
          ('left_rear','/sim/lidar/left/rear/points',PointCloud2),
          ('right_front','/sim/lidar/right/front/points',PointCloud2),
          ('right_rear','/sim/lidar/right/rear/points',PointCloud2),
          ('livox','/livox/lidar',CustomMsg),('registered','/cloud_registered_full',PointCloud2),
          ('odom','/aft_mapped_to_init',Odometry),('truth','/sim/ground_truth/odom',Odometry)]:
            self.create_subscription(typ,topic,lambda m,n=name:self.save(n,m),qos_profile_sensor_data)
    def save(self,name,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        # Reduce disk, DDS pressure and memory; odometry is retained at higher rate.
        interval=.05 if name in ('odom','truth') else (0.0 if name in ('livox','registered') else .3)
        if stamp-self.last.get(name,-1e9)<interval:return
        self.last[name]=stamp
        payload=serialize_message(msg);self.nbytes+=len(payload)
        self.db.execute('insert into messages values (?,?,?,?)',(name,stamp,msg.header.frame_id,payload))
        self.counts[name]=self.counts.get(name,0)+1
        if sum(self.counts.values())%20==0:self.db.commit()

def main():
    out=Path(os.environ['CAPTURE_OUT']);out.mkdir(parents=True,exist_ok=True)
    db=sqlite3.connect(out/'sensor_chain.sqlite');db.execute('create table messages (topic text, stamp real, frame text, data blob)')
    rclpy.init();node=Recorder(db);start=time.monotonic()
    try:
        while time.monotonic()-start<12 and node.nbytes<200_000_000:rclpy.spin_once(node,timeout_sec=.05)
        db.commit(); print('counts',node.counts,'bytes',node.nbytes,flush=True)
    finally:node.destroy_node();rclpy.shutdown();db.close()
if __name__=='__main__':main()
