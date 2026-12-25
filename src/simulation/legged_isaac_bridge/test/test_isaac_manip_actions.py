#!/usr/bin/env python3
"""Validate grasp/place command sequences against Isaac; no claim of physical grasp."""
import time
import math
from tf2_ros import Buffer, TransformListener
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from legged_skill_interfaces.action import GraspObject, PlaceObject
from legged_wbc_interfaces.msg import WbcStatus
from legged_wbc_interfaces.srv import SetMode
from sensor_msgs.msg import JointState
class Check(Node):
 def __init__(self):
  super().__init__('isaac_manip_check');self.status=None;self.fingers=None
  self.create_subscription(WbcStatus,'wbc/status',lambda m:setattr(self,'status',m),1)
  self.create_subscription(JointState,'wbc/gripper_state',lambda m:setattr(self,'fingers',dict(zip(m.name,m.position))),1)
  self.tf=Buffer()
  self.listener=TransformListener(self.tf,self)
  self.mode=self.create_client(SetMode,'wbc/set_mode');self.grasp=ActionClient(self,GraspObject,'skills/grasp_object');self.place=ActionClient(self,PlaceObject,'skills/place_object')
 def wait(self,pred,timeout=12):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   rclpy.spin_once(self,timeout_sec=.02)
   if self.status and self.status.mode==WbcStatus.FAULT: raise AssertionError(f'WBC fault: {self.status}')
   if pred():return
  raise AssertionError(f'timeout status={self.status} fingers={self.fingers}')
 def execute(self,client,goal,cls):
  f=client.send_goal_async(goal);self.wait(f.done);h=f.result();assert h.accepted
  r=h.get_result_async();self.wait(r.done,120);assert r.result().result.result_code==cls.Result.SUCCESS,r.result().result
  print(cls.__name__,r.result().result.message,flush=True)

def main():
 rclpy.init();n=Check()
 try:
  n.wait(lambda:n.mode.service_is_ready() and n.grasp.server_is_ready() and n.place.server_is_ready() and n.status and n.status.command_valid and n.fingers is not None,90)
  end=time.monotonic()+2;n.wait(lambda:time.monotonic()>=end,4)
  for _ in range(5):
   q=SetMode.Request();q.mode=SetMode.Request.WBC;f=n.mode.call_async(q);n.wait(f.done);a=f.result();assert a.queued
   n.wait(lambda:n.status.last_request_id==a.request_id)
   if n.status.last_request_accepted:break
   end=time.monotonic()+1;n.wait(lambda:time.monotonic()>=end,3)
  else: raise AssertionError('WBC mode rejected')
  n.wait(lambda:n.status.mode==WbcStatus.WBC,15)
  n.wait(lambda:n.tf.can_transform('map','base_link',rclpy.time.Time()))
  tf=n.tf.lookup_transform('map','base_link',rclpy.time.Time()).transform
  q=tf.rotation
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  g=GraspObject.Goal();g.object_id='synthetic'
  g.object_position=[tf.translation.x+.45*math.cos(yaw),tf.translation.y+.45*math.sin(yaw),.01]
  n.execute(n.grasp,g,GraspObject);n.wait(lambda:n.fingers['finger_joint1']<.003 and n.fingers['finger_joint2']>-.003,5)
  p=PlaceObject.Goal();p.object_id='synthetic'
  n.execute(n.place,p,PlaceObject);n.wait(lambda:n.fingers['finger_joint1']>.02 and n.fingers['finger_joint2']<-.02,5)
  print('ISAAC_MANIP_COMMAND_PASS',flush=True)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
