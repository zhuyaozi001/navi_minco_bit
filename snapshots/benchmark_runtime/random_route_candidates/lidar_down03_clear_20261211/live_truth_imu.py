#!/usr/bin/env python3
"""Diagnostic causal 200 Hz IMU synthesized from 100 Hz Gazebo sensor motion."""
import math
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time
LEVER=np.array([0.,-.2,.14]);G=np.array([0.,0.,-9.81])
class TruthImu(Node):
 def __init__(self):
  super().__init__('diagnostic_truth_imu');self.prev=None;self.count=0;self.rejected=0;self.pub=self.create_publisher(Imu,'/sim/imu',qos_profile_sensor_data);self.create_subscription(Odometry,'/sim/ground_truth/odom',self.receive,qos_profile_sensor_data)
 def receive(self,msg):
  t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=msg.twist.twist.linear;w=msg.twist.twist.angular;qq=np.array([q.x,q.y,q.z,q.w]);vb=np.array([v.x,v.y,v.z]);omega=np.array([w.x,w.y,w.z])
  if not np.isfinite(np.r_[qq,vb,omega]).all() or np.linalg.norm(qq)<.9 or np.linalg.norm(vb)>10:
   self.rejected+=1;self.prev=None;return
  rot=Rotation.from_quat(qq);vel=rot.apply(vb+np.cross(omega,LEVER));now=(t,rot,vel,omega)
  if self.prev is None:self.prev=now;return
  t0,r0,v0,w0=self.prev;dt=t-t0;self.prev=now
  if dt<=0 or dt>.03:self.rejected+=1;return
  n=round(dt/.005)
  if n<1 or abs(n*.005-dt)>.001:self.rejected+=1;return
  slerp=Slerp([t0,t],Rotation.from_quat([r0.as_quat(),rot.as_quat()]));aw=(vel-v0)/dt
  for k in range(1,n+1):
   z=t0+dt*k/n;rr=slerp([z])[0];a=rr.inv().apply(aw-G);gyro=w0*(1-k/n)+omega*k/n;quat=rr.as_quat();out=Imu();ns=round(z*1e9);out.header.stamp=Time(sec=ns//1000000000,nanosec=ns%1000000000);out.header.frame_id='sim_lidar';out.orientation.x,out.orientation.y,out.orientation.z,out.orientation.w=map(float,quat);out.angular_velocity.x,out.angular_velocity.y,out.angular_velocity.z=map(float,gyro);out.linear_acceleration.x,out.linear_acceleration.y,out.linear_acceleration.z=map(float,a);self.pub.publish(out);self.count+=1
  if self.count%2000==0:self.get_logger().info(f'truth imu published={self.count} rejected={self.rejected}')
def main():
 rclpy.init();n=TruthImu()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.get_logger().info(f'final published={n.count} rejected={n.rejected}');n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
