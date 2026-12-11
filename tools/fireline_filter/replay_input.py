"""Replay recorded LIO messages to isolated ROG inputs and save projection grids."""
import json
import os
import sqlite3
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2

class Replay(Node):
    def __init__(self):
        super().__init__('fireline_replay',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.cloud=self.create_publisher(PointCloud2,'/fireline/replay_cloud',qos_profile_sensor_data)
        self.odom=self.create_publisher(Odometry,'/fireline/replay_odom',qos_profile_sensor_data)
        self.grid=None
        self.frames={}
        self.latest={}
        self.create_subscription(OccupancyGrid,'/rog_map/layer_type',self.on_grid,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/rog_map/layer_reason',lambda m:self.on_frame('reason',m),qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/rog_map/layer_height_delta',lambda m:self.on_frame('height',m),qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/rog_map/raw_occupied',lambda m:self.on_frame('raw',m),qos_profile_sensor_data)
    def on_grid(self,msg):
        self.grid=msg
        self.on_frame('grid',msg)
    def on_frame(self,name,msg):
        self.latest[name]=msg
        key=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        self.frames.setdefault(key,{})[name]=msg
        for old in sorted(self.frames)[:-6]:del self.frames[old]

def cloud_array(msg):
    fields=[f for f in msg.fields if f.datatype==7 and f.count==1]
    dtype=np.dtype({'names':[f.name for f in fields], 'formats':['<f4']*len(fields),
                    'offsets':[f.offset for f in fields], 'itemsize':msg.point_step})
    return np.frombuffer(msg.data,dtype=dtype).copy()

def main():
    out=Path(os.environ['CAPTURE_OUT']);out.mkdir(parents=True,exist_ok=True)
    source=Path(os.environ['FIXED_INPUT']);db=sqlite3.connect(f'file:{source}?mode=ro',uri=True)
    rclpy.init();node=Replay();counts={'cloud':0,'odom':0};start=time.monotonic()
    try:
        # Allow DDS discovery before replay. Recorded cadence is wall-clock cadence.
        while time.monotonic()-start<2:rclpy.spin_once(node,timeout_sec=.05)
        start=time.monotonic()
        for elapsed,topic,data in db.execute('select elapsed,topic,data from messages order by rowid'):
            while time.monotonic()-start < elapsed:rclpy.spin_once(node,timeout_sec=.01)
            msg=deserialize_message(data,PointCloud2 if topic=='cloud' else Odometry)
            msg.header.stamp=node.get_clock().now().to_msg()
            (node.cloud if topic=='cloud' else node.odom).publish(msg);counts[topic]+=1
            rclpy.spin_once(node,timeout_sec=0)
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        if node.grid is None:raise RuntimeError('no ROG projection received')
        g=node.grid
        np.save(out/'grid.npy',np.asarray(g.data,dtype=np.int8))
        meta={'input':str(source),'published':counts,'stamp':g.header.stamp.sec+g.header.stamp.nanosec*1e-9,
              'frame':g.header.frame_id,'width':g.info.width,'height':g.info.height,
              'resolution':g.info.resolution,'origin':[g.info.origin.position.x,g.info.origin.position.y]}
        (out/'replay_result.json').write_text(json.dumps(meta,indent=2)+'\n')
        complete=[k for k,v in node.frames.items() if len(v)==4]
        if complete or len(node.latest)==4:
            key=max(complete) if complete else (node.grid.header.stamp.sec,node.grid.header.stamp.nanosec)
            f=node.frames[key] if complete else node.latest
            np.savez_compressed(out/'diagnostics.npz',grid=np.asarray(f['grid'].data,dtype=np.int8),
                reason=np.asarray(f['reason'].data,dtype=np.int8),height=cloud_array(f['height']),raw=cloud_array(f['raw']))
            (out/'diagnostics_meta.json').write_text(json.dumps({'stamp':key[0]+key[1]*1e-9,
                'origin':[f['grid'].info.origin.position.x,f['grid'].info.origin.position.y],
                'width':f['grid'].info.width,'height':f['grid'].info.height,
                'resolution':f['grid'].info.resolution,
                'topic_stamps':{n:m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for n,m in f.items()},
                'exact_match':bool(complete)},indent=2)+'\n')
        else: print('No matching diagnostic visualization bundle',flush=True)
        print(json.dumps(meta),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown();db.close()

if __name__=='__main__':main()
