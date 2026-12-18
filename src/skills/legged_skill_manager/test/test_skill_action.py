#!/usr/bin/env python3
"""Test real action server, behavior tree, coordinator and handover using fake WBC feedback."""
import subprocess, time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from legged_skill_interfaces.action import MoveEndEffector
from legged_wbc_interfaces.msg import ManualCommand, TaskTarget, WbcStatus
ROOT=Path(__file__).resolve().parents[4]
class Check(Node):
 def __init__(self):
  super().__init__('skill_action_test'); self.pose=[.45,0.,.578,1.,0.,0.,0.]
  self.status=self.create_publisher(WbcStatus,'wbc/status',1);self.manual=self.create_publisher(ManualCommand,'wbc/input/manual',1)
  self.create_subscription(TaskTarget,'wbc/task_target',self.command,1)
  self.create_timer(.02,self.send_status);self.client=ActionClient(self,MoveEndEffector,'skills/move_end_effector')
 def command(self,m): self.pose=[float(x) for x in m.ee_pose]
 def send_status(self):
  s=WbcStatus();s.mode=WbcStatus.WBC;s.feedback_fresh=True;s.command_valid=True;s.applied_ee_pose=self.pose;self.status.publish(s)
 def wait(self,pred,timeout=10,callback=lambda:None):
  until=time.monotonic()+timeout
  while time.monotonic()<until:
   callback();rclpy.spin_once(self,timeout_sec=.02)
   if pred():return
  raise AssertionError(f'timeout pose={self.pose}')
 def send_goal(self,x,duration):
  g=MoveEndEffector.Goal();g.target_pose=[x,0.,.578,1.,0.,0.,0.];g.duration_sec=duration
  f=self.client.send_goal_async(g);self.wait(f.done);h=f.result();assert h.accepted;return h

def main():
 rclpy.init();n=Check();prefix=ROOT/'install'
 config=ROOT/'src/teleop/legged_teleop/config/teleop.yaml'
 commands=[[str(prefix/'legged_wbc_controller/lib/legged_wbc_controller/command_coordinator'),'--ros-args','-p',f'config:={config}'],[str(prefix/'legged_skill_manager/lib/legged_skill_manager/skill_manager.py'),'--ros-args','-p',f'config:={config}','-p',f'skills_config:={ROOT}/simulator/config/skills.yaml']]
 procs=[subprocess.Popen(c) for c in commands]
 try:
  n.wait(n.client.server_is_ready,15);n.wait(lambda:n.pose[0]>.44)
  h=n.send_goal(.48,1.5);r=h.get_result_async();n.wait(r.done,8);assert r.result().result.result_code==MoveEndEffector.Result.SUCCESS,r.result().result
  assert abs(n.pose[0]-.48)<.002
  h=n.send_goal(.51,2.0);r=h.get_result_async();n.wait(lambda:n.pose[0]>.483,5)
  manual=ManualCommand();manual.active=True;manual.base_velocity=[.1,0.,0.]
  n.wait(r.done,5,lambda:n.manual.publish(manual));assert r.result().result.result_code==MoveEndEffector.Result.MANUAL_TAKEOVER,r.result().result
  manual.active=False;manual.base_velocity=[0.,0.,0.];n.manual.publish(manual)
  t=time.monotonic()+.5;n.wait(lambda:time.monotonic()>t)
  h=n.send_goal(.48,2.0);r=h.get_result_async()
  cancel=h.cancel_goal_async();n.wait(cancel.done);n.wait(r.done);assert r.result().result.result_code==MoveEndEffector.Result.CANCELED
  print('SKILL_ACTION_PASS',flush=True)
 finally:
  for p in procs:p.terminate()
  for p in procs:p.wait(timeout=6)
  n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
