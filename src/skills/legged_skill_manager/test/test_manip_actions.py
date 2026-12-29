#!/usr/bin/env python3
"""Exercise grasp/place action sequences and manual interruption with fake WBC."""
import math, subprocess, tempfile, time
from pathlib import Path
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.node import Node
from rclpy.action import ActionClient
from legged_skill_interfaces.action import GraspObject, PlaceObject
from legged_wbc_interfaces.msg import ManualCommand, TaskTarget, WbcStatus
from std_msgs.msg import Int8
ROOT=Path(__file__).resolve().parents[4]
class Check(Node):
 def __init__(self):
  super().__init__('manip_action_test');self.pose=[.45,0.,.578,1.,0.,0.,0.];self.grips=[];self.targets=[]
  self.tf=TransformBroadcaster(self);self.localize=True;self.base_y=3.
  self.base=self.create_publisher(PoseStamped,'/mujoco/sim/base_pose',1)
  self.status=self.create_publisher(WbcStatus,'wbc/status',1);self.manual=self.create_publisher(ManualCommand,'wbc/input/manual',1)
  self.create_subscription(TaskTarget,'wbc/task_target',self.on_target,1);self.create_subscription(Int8,'wbc/gripper_request',lambda m:self.grips.append(m.data),10)
  self.create_timer(.02,self.publish_status);self.grasp=ActionClient(self,GraspObject,'skills/grasp_object');self.place=ActionClient(self,PlaceObject,'skills/place_object')
 def on_target(self,m):self.pose=[float(v) for v in m.ee_pose];self.targets.append(self.pose)
 def publish_status(self):
  stamp=self.get_clock().now().to_msg()
  pose=PoseStamped();pose.header.stamp=stamp;pose.header.frame_id='world'
  pose.pose.orientation.w=1.;self.base.publish(pose)
  tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='map';tf.child_frame_id='base_link'
  tf.transform.translation.x=2.;tf.transform.translation.y=self.base_y
  tf.transform.rotation.z=tf.transform.rotation.w=math.sqrt(.5)
  if self.localize:self.tf.sendTransform(tf)
  s=WbcStatus();s.mode=WbcStatus.WBC;s.feedback_fresh=True;s.command_valid=True;s.applied_ee_pose=self.pose;self.status.publish(s)
 def wait(self,p,timeout=10,send=lambda:None):
  deadline=time.monotonic()+timeout
  while time.monotonic()<deadline:
   send();rclpy.spin_once(self,timeout_sec=.02)
   if p():return
  raise AssertionError(f'timeout: pose={self.pose} grips={self.grips[-10:]}')
 def send(self,client,goal):
  f=client.send_goal_async(goal);self.wait(f.done);handle=f.result();assert handle.accepted;return handle

def main():
 rclpy.init();n=Check();prefix=ROOT/'install';config=ROOT/'src/teleop/legged_teleop/config/teleop.yaml'
 with tempfile.TemporaryDirectory() as tmp:
  skills=Path(tmp)/'skills.yaml'
  cfg=yaml.safe_load((ROOT/'simulator/config/skills.yaml').read_text())
  cfg['grasp'].update(target_source='map',forward_offset=0.,lateral_offset=0.,height_above_center=.01,pitch_rad=math.radians(35))
  cfg['place']['bin_position']=[2.,3.37,.30]
  cfg.update(gripper_command_sec=.2,settle_sec=0.)
  skills.write_text(yaml.safe_dump(cfg))
  cmds=[[str(prefix/'legged_wbc_controller/lib/legged_wbc_controller/command_coordinator'),'--ros-args','-p',f'config:={config}'],[str(prefix/'legged_skill_manager/lib/legged_skill_manager/skill_manager.py'),'--ros-args','-p',f'config:={config}','-p',f'skills_config:={skills}','-p','max_linear_speed:=0.5','-p','max_angular_speed:=3.0']]
  procs=[subprocess.Popen(c) for c in cmds]
  try:
   n.wait(lambda:n.grasp.server_is_ready() and n.place.server_is_ready(),15);n.wait(lambda:len(n.targets)>20 and n.status.get_subscription_count()>=2)
   g=GraspObject.Goal();g.object_id='test';g.object_position=[2.,3.45,.01]
   h=n.send(n.grasp,g);r=h.get_result_async()
   # At yaw +90 degrees, a 19 cm retreat along map Y increases local X.
   n.wait(lambda:n.pose[2]<.35)
   n.base_y=2.81
   n.wait(r.done,15);assert r.result().result.result_code==GraspObject.Result.SUCCESS,r.result().result
   assert 1 in n.grips and -1 in n.grips and n.grips.index(1)<n.grips.index(-1),n.grips
   assert math.dist(n.pose[:3],[.61,0.,.40])<.002,n.pose
   assert any(math.dist(v[:3],[.64,0.,.02])<.002 for v in n.targets)
   assert max(math.dist(a[:3],b[:3]) for a,b in zip(n.targets,n.targets[1:]))<.035
   assert abs(n.pose[5]-math.sin(math.radians(35)/2))<.01,n.pose
   n.grips.clear();p=PlaceObject.Goal();p.object_id='test'
   wrong=PlaceObject.Goal(object_id='other')
   h=n.send(n.place,wrong);r=h.get_result_async();n.wait(r.done,5)
   assert r.result().result.result_code==PlaceObject.Result.INVALID_GOAL
   n.targets.clear()
   h=n.send(n.place,p);r=h.get_result_async()
   n.wait(r.done,15);assert r.result().result.result_code==PlaceObject.Result.SUCCESS,r.result().result
   assert 1 in n.grips and -1 not in n.grips,n.grips
   assert any(math.dist(v[:3],[.64,0.,.02])<.002 for v in n.targets)
   assert max(abs(v[1]) for v in n.targets)<.02
   h=n.send(n.place,p);r=h.get_result_async();n.wait(r.done,5)
   assert r.result().result.result_code==PlaceObject.Result.INVALID_GOAL
   assert math.dist(n.pose[:3],cfg['place']['home_position'])<.002
   n.base_y=3.
   invalid=GraspObject.Goal();invalid.object_id='out_of_range';invalid.object_position=[.45,0.,.57]
   h=n.send(n.grasp,invalid);r=h.get_result_async();n.wait(r.done,5);assert r.result().result.result_code==GraspObject.Result.INVALID_GOAL,r.result().result
   n.localize=False
   deadline=time.monotonic()+.65
   n.wait(lambda:time.monotonic()>deadline)
   n.grips.clear()
   h=n.send(n.grasp,g);r=h.get_result_async();n.wait(r.done,5)
   assert r.result().result.result_code==GraspObject.Result.INVALID_GOAL and 'timestamp' in r.result().result.message
   assert not n.grips
   n.localize=True
   deadline=time.monotonic()+.15
   n.wait(lambda:time.monotonic()>deadline)
   n.grips.clear()
   h=n.send(n.grasp,g);r=h.get_result_async()
   n.wait(lambda:1 in n.grips)
   n.localize=False
   n.wait(r.done,5)
   assert 'timestamp' in r.result().result.message and -1 not in n.grips
   n.localize=True
   deadline=time.monotonic()+.15
   n.wait(lambda:time.monotonic()>deadline)
   n.grips.clear();g.object_position=[2.,3.46,.01];h=n.send(n.grasp,g);r=h.get_result_async();n.wait(lambda:1 in n.grips,5)
   manual=ManualCommand();manual.active=True;manual.base_velocity=[.1,0.,0.]
   n.wait(r.done,5,lambda:n.manual.publish(manual));assert r.result().result.result_code==GraspObject.Result.MANUAL_TAKEOVER,r.result().result
   manual.active=False;manual.base_velocity=[0.,0.,0.];n.manual.publish(manual)
   print('MANIP_ACTION_PASS',flush=True)
  finally:
   for p in procs:p.terminate()
   for p in procs:p.wait(timeout=6)
   n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
