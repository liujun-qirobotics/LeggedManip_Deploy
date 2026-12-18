#!/usr/bin/env python3
"""Measure image arrival frequency, TF and WBC transitions against a running simulation."""
import math,os,time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import Image,CameraInfo
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseStamped
from legged_wbc_interfaces.msg import WbcStatus,TaskTarget
from legged_wbc_interfaces.srv import SetMode

class Check(Node):
 def __init__(self):
  super().__init__('parallel_camera_wbc_check');self.status=None;self.pose=None;self.frames={};self.ts={};self.transforms={};self.last_status=None;self.gaps=[]
  self.subs=[]
  for name in ('head','wrist'):
   for channel in ('rgb','depth'):
    key=f'{name}/{channel}';self.frames[key]=[];self.ts[key]=[]
    self.subs.append(self.create_subscription(Image,f'camera/{key}',lambda m,k=key:self.frame(k,m),1))
  self.subs.append(self.create_subscription(TFMessage,'/tf_static',self.tf,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)))
  self.subs.append(self.create_subscription(WbcStatus,'wbc/status',self.st,1))
  self.subs.append(self.create_subscription(PoseStamped,'isaac/base_pose',lambda m:setattr(self,'pose',m),1))
  self.client=self.create_client(SetMode,'wbc/set_mode');self.pub=self.create_publisher(TaskTarget,'wbc/task_target',1)
 def frame(self,k,m):
  assert (m.width,m.height)==(640,480)
  self.frames[k].append(time.monotonic());self.ts[k].append((m.header.stamp.sec,m.header.stamp.nanosec))
 def tf(self,m):
  for t in m.transforms:self.transforms[t.child_frame_id]=t
 def st(self,m):
  now=time.monotonic()
  if self.last_status is not None:self.gaps.append(now-self.last_status)
  self.last_status=now;self.status=m
 def wait(self,pred,timeout):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   rclpy.spin_once(self,timeout_sec=.01)
   if self.status and self.status.mode==WbcStatus.FAULT:raise AssertionError(f'WBC fault: {self.status}')
   if pred():return
  raise AssertionError(f'timeout; status={self.status}, frames={[len(v) for v in self.frames.values()]}')
 def request(self,mode):
  deadline=time.monotonic()+12
  while time.monotonic()<deadline:
   req=SetMode.Request();req.mode=mode;f=self.client.call_async(req);self.wait(f.done,5);res=f.result();assert res.queued,res.reason
   self.wait(lambda:self.status and self.status.last_request_id==res.request_id,5)
   if self.status.last_request_accepted:return
   until=time.monotonic()+.5;self.wait(lambda:time.monotonic()>=until,2)
  raise AssertionError(f'mode {mode} not accepted: {self.status}')

def main():
 rclpy.init();n=Check()
 try:
  n.wait(lambda:n.client.service_is_ready() and n.status and n.status.command_valid and n.pose and all(n.frames.values()) and len(n.transforms)>=2,120)
  assert n.transforms['head_camera_optical_frame'].header.frame_id=='base'
  assert n.transforms['wrist_camera_optical_frame'].header.frame_id=='end_effector'
  head=n.transforms['head_camera_optical_frame'].transform
  wrist=n.transforms['wrist_camera_optical_frame'].transform
  assert abs(head.translation.x-.27)<1e-6 and abs(head.translation.z-.10)<1e-6
  assert abs(wrist.translation.x)<1e-6 and abs(wrist.translation.y)<1e-6 and abs(wrist.translation.z)<1e-6
  for q in (head.rotation,wrist.rotation):assert abs(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z-1)<1e-6
  assert all(abs(a-b)<1e-5 for a,b in zip((head.rotation.w,head.rotation.x,head.rotation.y,head.rotation.z),(.4304593,-.5609855,.5609855,-.4304593)))
  assert all(abs(a-b)<1e-6 for a,b in zip((wrist.rotation.w,wrist.rotation.x,wrist.rotation.y,wrist.rotation.z),(.5,-.5,.5,-.5)))
  end=time.monotonic()+2;n.wait(lambda:time.monotonic()>=end,4)
  n.request(SetMode.Request.WBC);n.wait(lambda:n.status.mode==WbcStatus.WBC,15)
  x0=n.pose.pose.position.x;y0=n.pose.pose.position.y
  for key in n.frames:n.frames[key].clear();n.ts[key].clear()
  n.gaps.clear();start=time.monotonic();end=start+float(os.environ.get("CAMERA_TEST_SECONDS", "10"));next_cmd=0
  while time.monotonic()<end:
   now=time.monotonic()
   if now>=next_cmd:
    cmd=TaskTarget();cmd.base_velocity=[0.25 if now-start<3 else 0.,0.,0.];cmd.ee_pose=[.45,0.,.578-1.42953968,1.,0.,0.,0.];n.pub.publish(cmd);next_cmd=now+.02
   n.wait(lambda:True,.2)
  d=math.hypot(n.pose.pose.position.x-x0,n.pose.pose.position.y-y0);assert d>.1,f'movement {d}'
  fps={k:(len(v)-1)/(v[-1]-v[0]) if len(v)>1 else 0 for k,v in n.frames.items()}
  print('PARALLEL_FPS',fps,'movement',d,'max_status_gap_ms',max(n.gaps,default=0)*1000,flush=True)
  if os.environ.get("CHECK_HOLD", "1") == "1":
   n.request(SetMode.Request.HOLD);n.wait(lambda:n.status.mode==WbcStatus.HOLD,15)
   print('WBC_RETURN_HOLD_PASS',flush=True)
  for key,value in fps.items():
   assert value>=29.,f'{key} only {value:.2f} Hz (expected at least 29 Hz)'
   assert len(set(n.ts[key]))==len(n.ts[key]),f'duplicate timestamps {key}'
  print("PARALLEL_CAMERA_WBC_PASS", "hold_checked="+os.environ.get("CHECK_HOLD", "1"),flush=True)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
