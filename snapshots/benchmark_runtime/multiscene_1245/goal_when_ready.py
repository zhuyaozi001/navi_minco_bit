#!/usr/bin/env python3
"""Send the experiment goal after localization is trusted; retry rejected goals."""
import os
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
class Goal(Node):
 def __init__(self):
  super().__init__('screen_goal_when_ready');self.client=ActionClient(self,NavigateToPose,'navigate_to_pose');self.clock=None;self.trusted=False;self.pending=False;self.accepted=False;self.last_attempt=None;self.create_subscription(Clock,'/clock',self.on_clock,10);self.create_subscription(String,'/backend_node/localization_state',self.on_state,10);self.create_timer(.1,self.tick)
 def on_clock(self,m):self.clock=m.clock
 def on_state(self,m):
  fields=dict(x.split('=',1) for x in m.data.split(';') if '=' in x);self.trusted=fields.get('pose_trusted')=='true'
 def tick(self):
  if self.accepted or self.pending or self.clock is None or not self.trusted or not self.client.server_is_ready():return
  now=self.clock.sec+self.clock.nanosec*1e-9
  if now<float(os.environ.get('GOAL_DELAY','5')) or (self.last_attempt is not None and now-self.last_attempt<1):return
  goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.clock;goal.pose.pose.position.x=float(os.environ['GOAL_X']);goal.pose.pose.position.y=float(os.environ['GOAL_Y']);goal.pose.pose.orientation.w=1.;self.pending=True;self.last_attempt=now;self.get_logger().info('sending goal at sim %.3f'%now);self.client.send_goal_async(goal).add_done_callback(self.on_accept)
 def on_accept(self,f):
  self.pending=False
  try:h=f.result()
  except Exception as e:self.get_logger().warning('goal request failed: '+str(e));return
  self.accepted=h.accepted;self.get_logger().info('goal accepted: '+str(h.accepted))
  if h.accepted:h.get_result_async().add_done_callback(lambda x:self.get_logger().info('result status '+str(x.result().status)))
rclpy.init();n=Goal()
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:
 n.destroy_node()
 if rclpy.ok():rclpy.shutdown()
