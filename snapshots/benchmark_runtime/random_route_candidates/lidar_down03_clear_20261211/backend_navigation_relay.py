#!/usr/bin/env python3
"""Experimental adapter: trusted backend map-frame sensor odometry to navigation."""
import copy,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
LEVER=np.array([0.,-.2,.14])
class Relay(Node):
 def __init__(self):
  super().__init__('backend_navigation_relay');self.out=Path(sys.argv[1]);self.trusted=False;self.count={'input':0,'published':0,'untrusted':0};self.pub=self.create_publisher(Odometry,'/aft_mapped_to_init',200);self.tf=TransformBroadcaster(self);self.create_subscription(String,'/backend_node/localization_state',self.state,20);self.create_subscription(Odometry,'/localization/odometry',self.odom,200)
 def state(self,m):
  d=dict(x.split('=',1) for x in m.data.split(';') if '=' in x);self.trusted=d.get('pose_trusted')=='true'
 def odom(self,m):
  self.count['input']+=1
  if not self.trusted:self.count['untrusted']+=1;return
  o=copy.deepcopy(m);o.header.frame_id='map';o.child_frame_id='body';self.pub.publish(o);p=o.pose.pose.position;q=o.pose.pose.orientation;v=np.array([p.x,p.y,p.z]);r=Rotation.from_quat([q.x,q.y,q.z,q.w]);yaw=r.as_euler('xyz')[2];base=v-r.apply(LEVER);transforms=[]
  for child,xyz,ori in [('body',v,r),('base_link',base,Rotation.from_euler('z',yaw)),('slambase',v,Rotation.from_euler('z',yaw))]:
   t=TransformStamped();t.header.stamp=o.header.stamp;t.header.frame_id='map';t.child_frame_id=child;t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz);qq=ori.as_quat();t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,qq);transforms.append(t)
  self.tf.sendTransform(transforms);self.count['published']+=1
 def close(self):self.out.write_text(json.dumps(self.count,indent=2)+'\n')
rclpy.init(args=[sys.argv[0]]);n=Relay()
try:rclpy.spin(n)
finally:n.close();n.destroy_node();rclpy.shutdown()
