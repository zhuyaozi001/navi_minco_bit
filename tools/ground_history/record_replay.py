"""Record timestamped projection and raw occupied columns during fixed-input replay."""
import json, os, sqlite3, time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'fireline_filter'))
from replay_input import Replay, cloud_array

# Gate A: retain a compact region around previously observed erroneous columns.
X0, X1, Y0, Y1 = 1.6, 2.3, 0.1, 0.8
class Recorder(Replay):
    def __init__(self, out):
        self.output = open(out / 'history.jsonl', 'w', buffering=1)
        self.completed = set()
        super().__init__()
    def on_frame(self, name, msg):
        super().on_frame(name, msg)
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        stamp = key[0] + key[1] * 1e-9
        if name == 'raw':
            p = cloud_array(msg)
            p = p[(p['x'] >= X0) & (p['x'] < X1) & (p['y'] >= Y0) & (p['y'] < Y1)]
            self.output.write(json.dumps({'type':'raw', 'stamp':stamp, 'points':[[float(q['x']),float(q['y']),float(q['z'])] for q in p]}, allow_nan=False)+'\n')
        f = self.frames[key]
        if key in self.completed or not all(k in f for k in ('grid','reason','height')): return
        self.completed.add(key)
        g = f['grid']; w=g.info.width; h=g.info.height; res=g.info.resolution
        ox=g.info.origin.position.x; oy=g.info.origin.position.y
        grid=np.asarray(g.data,dtype=np.int16).reshape(h,w)
        reason=np.asarray(f['reason'].data,dtype=np.int16).reshape(h,w)
        heights=cloud_array(f['height']); lookup={}
        for p in heights:
            x,y=float(p['x']),float(p['y'])
            if X0<=x<X1 and Y0<=y<Y1:
                ix=int(np.floor((x-ox)/res)); iy=int(np.floor((y-oy)/res))
                lookup[(ix,iy)]={k:(float(p[k]) if np.isfinite(p[k]) else None) for k in ('ground_z','ceiling_z','vertical_clearance','body_occupied','body_free','body_unknown')}
        cells=[]
        for iy in range(max(0,int(np.floor((Y0-oy)/res))),min(h,int(np.ceil((Y1-oy)/res)))):
            for ix in range(max(0,int(np.floor((X0-ox)/res))),min(w,int(np.ceil((X1-ox)/res)))):
                x=ox+(ix+.5)*res; y=oy+(iy+.5)*res
                if X0<=x<X1 and Y0<=y<Y1:
                    cells.append({'x':round(x,5),'y':round(y,5),'grid':int(grid[iy,ix]),'reason':int(reason[iy,ix]),**lookup.get((ix,iy),{})})
        self.output.write(json.dumps({'type':'projection','stamp':stamp,'resolution':res,'cells':cells},allow_nan=False)+'\n')

def main():
    out=Path(os.environ['CAPTURE_OUT']);out.mkdir(parents=True,exist_ok=True)
    source=Path(os.environ['FIXED_INPUT']);db=sqlite3.connect(f'file:{source}?mode=ro',uri=True)
    rclpy.init(); node=Recorder(out); counts={'cloud':0,'odom':0}
    try:
        t=time.monotonic()
        while time.monotonic()-t<2:rclpy.spin_once(node,timeout_sec=.05)
        t=time.monotonic()
        for elapsed,topic,data in db.execute('select elapsed,topic,data from messages order by rowid'):
            while time.monotonic()-t<elapsed:rclpy.spin_once(node,timeout_sec=.01)
            msg=deserialize_message(data,PointCloud2 if topic=='cloud' else Odometry)
            msg.header.stamp=node.get_clock().now().to_msg()
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            if topic == 'cloud':
                p=cloud_array(msg)
                p=p[(p['x']>=X0)&(p['x']<X1)&(p['y']>=Y0)&(p['y']<Y1)]
                node.output.write(json.dumps({'type':'input_cloud','stamp':stamp,'frame':msg.header.frame_id,'points':[[float(q['x']),float(q['y']),float(q['z'])] for q in p if np.isfinite(q['z'])]},allow_nan=False)+'\n')
            else:
                q=msg.pose.pose
                node.output.write(json.dumps({'type':'input_odom','stamp':stamp,'frame':msg.header.frame_id,'position':[q.position.x,q.position.y,q.position.z],'orientation':[q.orientation.x,q.orientation.y,q.orientation.z,q.orientation.w]},allow_nan=False)+'\n')
            (node.cloud if topic=='cloud' else node.odom).publish(msg);counts[topic]+=1
            rclpy.spin_once(node,timeout_sec=0)
        end=time.monotonic()+3
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        (out/'capture_meta.json').write_text(json.dumps({'input':str(source),'published':counts,'projection_frames':len(node.completed),'region':[X0,X1,Y0,Y1]},indent=2)+'\n')
        print('published',counts,'projection_frames',len(node.completed),flush=True)
    finally:
        node.output.close();node.destroy_node();rclpy.shutdown();db.close()
if __name__=='__main__':main()
