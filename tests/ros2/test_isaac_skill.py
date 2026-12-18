#!/usr/bin/env python3
"""Test an action against Isaac WBC and verify manual takeover abort."""
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from legged_skill_interfaces.action import MoveEndEffector
from legged_wbc_interfaces.msg import WbcStatus, ManualCommand
from legged_wbc_interfaces.srv import SetMode
class Check(Node):
 def __init__(self):
  super().__init__('isaac_skill_check');self.status=None
  self.create_subscription(WbcStatus,'wbc/status',lambda m:setattr(self,'status',m),1)
  self.mode=self.create_client(SetMode,'wbc/set_mode');self.action=ActionClient(self,MoveEndEffector,'skills/move_end_effector')
  self.manual=self.create_publisher(ManualCommand,'wbc/input/manual',1)
 def wait(self,condition,timeout=10,send=lambda:None):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   send();rclpy.spin_once(self,timeout_sec=.02)
   if condition():return
  raise AssertionError(f'timeout: status={self.status}')
 def goal(self,x,duration):
  m=MoveEndEffector.Goal();m.target_pose=[x,0.,float(.578-1.42953968),1.,0.,0.,0.];m.duration_sec=duration
  f=self.action.send_goal_async(m);self.wait(f.done);h=f.result();assert h.accepted;return h

def main():
 rclpy.init();n=Check()
 try:
  n.wait(lambda:n.mode.service_is_ready() and n.action.server_is_ready() and n.status and n.status.command_valid,90)
  until=time.monotonic()+2.;n.wait(lambda:time.monotonic()>=until,4)
  for attempt in range(5):
   req=SetMode.Request();req.mode=SetMode.Request.WBC;f=n.mode.call_async(req);n.wait(f.done);res=f.result();assert res.queued
   n.wait(lambda:n.status.last_request_id==res.request_id)
   if n.status.last_request_accepted:break
   until=time.monotonic()+1.;n.wait(lambda:time.monotonic()>=until,3)
  else: raise AssertionError('WBC mode request was not accepted')
  n.wait(lambda:n.status.mode==WbcStatus.WBC,15)
  h=n.goal(.47,2.0);result=h.get_result_async();n.wait(result.done,10);assert result.result().result.result_code==MoveEndEffector.Result.SUCCESS,result.result().result
  assert abs(n.status.applied_ee_pose[0]-.47)<.002
  h=n.goal(.49,2.0);result=h.get_result_async();n.wait(lambda:n.status.applied_ee_pose[0]>.472,6)
  manual=ManualCommand();manual.active=True;manual.base_velocity=[.1,0.,0.]
  n.wait(result.done,5,lambda:n.manual.publish(manual))
  assert result.result().result.result_code==MoveEndEffector.Result.MANUAL_TAKEOVER,result.result().result
  manual.active=False;manual.base_velocity=[0.,0.,0.];n.manual.publish(manual)
  print('ISAAC_SKILL_ACTION_PASS',flush=True)
 finally:
  n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
