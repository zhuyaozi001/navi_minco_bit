"""Record bounded original LIO input for repeatable ROG-only replay."""
import os
import sqlite3
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

class Recorder(Node):
    def __init__(self, db):
        super().__init__('fireline_input_recorder')
        self.db=db
        self.start=time.monotonic()
        for name,topic,typ in [('cloud','/cloud_registered_full',PointCloud2),
                               ('odom','/aft_mapped_to_init',Odometry)]:
            self.create_subscription(typ, topic, lambda m,n=name:self.save(n,m), qos_profile_sensor_data)
    def save(self,name,msg):
        self.db.execute('insert into messages values (?,?,?)',
                        (time.monotonic()-self.start,name,serialize_message(msg)))

def main():
    out=Path(os.environ['CAPTURE_OUT']);out.mkdir(parents=True,exist_ok=True)
    db=sqlite3.connect(out/'lio_inputs.sqlite');db.execute('create table messages (elapsed real, topic text, data blob)')
    rclpy.init();node=Recorder(db)
    try:
        while time.monotonic()-node.start < 10:
            rclpy.spin_once(node,timeout_sec=.05)
        db.commit()
        print('counts:',db.execute('select topic,count(*) from messages group by topic').fetchall(),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown();db.close()

if __name__=='__main__': main()
