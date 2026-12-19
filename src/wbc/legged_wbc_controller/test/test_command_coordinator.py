#!/usr/bin/env python3
"""Integration test for WBC source arbitration and handover."""
import subprocess, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int8
from legged_wbc_interfaces.msg import ManualCommand, TaskTarget, WbcStatus, SkillTarget, SkillGripper, SkillInterruption
from legged_wbc_interfaces.srv import SkillSession
from rclpy.qos import QoSProfile, DurabilityPolicy
ROOT = Path(__file__).resolve().parents[4]
class Check(Node):
 def __init__(self):
  super().__init__('coordinator_check'); self.out=None;self.paused=None;self.grips=[]
  self.events=[];self.session=self.create_client(SkillSession,'wbc/skill_session')
  self.create_subscription(SkillInterruption,'wbc/skill_interruption',lambda m:self.events.append(m),QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.status=self.create_publisher(WbcStatus,'wbc/status',1);self.nav=self.create_publisher(Twist,'wbc/input/navigation',1)
  self.manual=self.create_publisher(ManualCommand,'wbc/input/manual',1);self.skill=self.create_publisher(SkillTarget,'wbc/input/skill',1)
  self.skill_grip=self.create_publisher(SkillGripper,'wbc/input/skill_gripper',1)
  self.create_subscription(TaskTarget,'wbc/task_target',lambda m:setattr(self,'out',m),1)
  self.create_subscription(Bool,'wbc/manual_pause',lambda m:setattr(self,'paused',m.data),1)
  self.create_subscription(Int8,'wbc/gripper_request',lambda m:self.grips.append(m.data),1)
  self.create_timer(.02,self.send_status)
 def send_status(self):
  s=WbcStatus();s.mode=WbcStatus.WBC;s.feedback_fresh=True;s.command_valid=True;s.applied_ee_pose=[.45,0.,.578,1.,0.,0.,0.];self.status.publish(s)
 def pump(self, seconds, publish=lambda:None):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   publish();rclpy.spin_once(self,timeout_sec=.02)
 def wait(self,pred, timeout=4, publish=lambda:None):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   publish();rclpy.spin_once(self,timeout_sec=.02)
   if pred():return
  raise AssertionError(f'timeout: out={self.out}, paused={self.paused}, grips={self.grips}')
 def start(self):
  self.wait(self.session.service_is_ready)
  req=SkillSession.Request();req.operation=SkillSession.Request.START
  future=self.session.call_async(req);self.wait(future.done);r=future.result();assert r.accepted,r.reason;return r.session_id
 def target(self,v,x,session):
  t=SkillTarget();t.session_id=session;t.target.base_velocity=[v,0.,0.];t.target.ee_pose=[x,0.,.578,1.,0.,0.,0.];return t

def main():
 rclpy.init();n=Check();binary=ROOT/'install/legged_wbc_controller/lib/legged_wbc_controller/command_coordinator'
 p=subprocess.Popen([str(binary),'--ros-args','-p',f'config:={ROOT}/src/teleop/legged_teleop/config/teleop.yaml'])
 try:
  n.wait(lambda:n.out is not None and n.paused is False)
  nav=Twist();nav.linear.x=.6;nav.linear.y=-.2;nav.angular.z=.8
  send=lambda:n.nav.publish(nav)
  n.wait(lambda:n.out.base_velocity[0]>0,publish=send)
  assert all(abs(v-e)<1e-5 for v,e in zip(n.out.base_velocity,(.008,-.008,.008)))
  n.wait(lambda:n.out.base_velocity[0]>.599,publish=send)
  assert abs(n.out.base_velocity[1]+.2)<1e-5
  nav.linear.x=.1;nav.linear.y=0.;nav.angular.z=-.5
  n.wait(lambda:n.out.base_velocity[0]<.11,publish=send)
  assert abs(n.out.base_velocity[0]-.1)<1e-5 and list(n.out.base_velocity[1:])==[0.,0.]
  n.wait(lambda:n.out.base_velocity[2]<-.03,publish=send)
  nav=Twist()
  n.wait(lambda:not any(n.out.base_velocity),publish=send)
  nav.linear.x=.4
  n.wait(lambda:n.out.base_velocity[0]>.39,publish=lambda:n.nav.publish(nav))
  n.wait(lambda:abs(n.out.base_velocity[0])<.01,timeout=2)
  n.wait(lambda:n.out.base_velocity[0]>0,publish=send)
  assert abs(n.out.base_velocity[0]-.008)<1e-5
  session=n.start();skill=n.target(.2,.55,session)
  n.wait(lambda:n.out.ee_pose[0]>.54,publish=lambda:n.skill.publish(skill))
  n.pump(.4,lambda:n.nav.publish(nav));assert abs(n.out.base_velocity[0])<.01, 'navigation took over during an active skill session'
  g=SkillGripper();g.session_id=session;g.command=-1
  n.wait(lambda:n.grips==[-1],publish=lambda:(n.skill.publish(skill),n.skill_grip.publish(g)))
  n.grips.clear()
  m=ManualCommand();m.active=True;m.base_velocity=[-.3,0.,0.];m.arm_rate=[0.,.05,0.];m.gripper=1
  n.wait(lambda:n.paused is True and n.out.base_velocity[0]<-.29 and n.grips==[1],publish=lambda:n.manual.publish(m))
  n.pump(.15,lambda:(n.manual.publish(m),n.skill.publish(skill),n.skill_grip.publish(g)))
  assert len(n.events)==1 and n.events[0].session_id==session and n.events[0].reason==SkillInterruption.MANUAL_TAKEOVER
  assert n.out.base_velocity[0]<-.29 and len(n.grips)==1
  m.active=False;m.base_velocity=[0.,0.,0.];m.arm_rate=[0.,0.,0.];m.gripper=0;n.manual.publish(m)
  n.wait(lambda:n.paused is False,timeout=3)
  n.pump(.4,lambda:(n.skill.publish(skill),n.skill_grip.publish(g)));assert abs(n.out.base_velocity[0])<.01 and n.grips==[1], 'interrupted session regained control'
  new_session=n.start();assert new_session!=session
  skill=n.target(.2,.55,new_session)
  n.wait(lambda:n.out.base_velocity[0]>.19,publish=lambda:n.skill.publish(skill))
  m.active=True;m.base_velocity=[.3,0.,0.];m.gripper=0
  n.wait(lambda:n.paused is True and n.out.base_velocity[0]>.29,publish=lambda:n.manual.publish(m))
  n.wait(lambda:n.paused is False and abs(n.out.base_velocity[0])<.01,timeout=3)
  print('COORDINATOR_PASS',flush=True)
 finally:
  p.terminate();p.wait(timeout=5);n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
