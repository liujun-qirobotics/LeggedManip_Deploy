#!/usr/bin/env python3
"""Exercise the Linux joystick adapter with synthetic js_event records and ROS 2."""
import os, struct, subprocess, tempfile, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from legged_wbc_interfaces.msg import WbcStatus, ManualCommand
from legged_wbc_interfaces.srv import SetMode
from std_msgs.msg import Int8

ROOT = Path(__file__).resolve().parents[4]
class Check(Node):
    def __init__(self):
        super().__init__('gamepad_integration_check')
        self.requests=[];self.task=None;self.grip=None;self.mode=WbcStatus.HOLD
        self.status_pub=self.create_publisher(WbcStatus,'wbc/status',1)
        self.create_subscription(ManualCommand,'wbc/input/manual',self.on_manual,1)
        self.create_service(SetMode,'wbc/set_mode',self.on_request)
        self.create_timer(.02,self.send_status)
    def send_status(self):
        s=WbcStatus();s.mode=self.mode;s.applied_ee_pose=[.45,0.,-.85153968,1.,0.,0.,0.];self.status_pub.publish(s)
    def on_manual(self,m):
        self.task=m
        if m.gripper: self.grip=m.gripper
    def on_request(self,req,res):
        self.requests.append(req.mode);res.queued=True;res.request_id=len(self.requests);res.reason='test';return res
    def wait(self,pred,timeout=5):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.02)
            if pred():return
        raise AssertionError(f'timed out: requests={self.requests}, task={self.task}, grip={self.grip}')
def main():
    rclpy.init();node=Check()
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'js';os.mkfifo(path);fd=os.open(path,os.O_RDWR|os.O_NONBLOCK)
        binary=ROOT/'install/legged_teleop/lib/legged_teleop/gamepad_node'
        process=subprocess.Popen([str(binary),'--ros-args','-p',f'device:={path}','-p',f'config:={ROOT}/src/teleop/legged_teleop/config/teleop.yaml','-p','ground_height:=-1.42953968'])
        def event(kind,num,value):os.write(fd,struct.pack('IhBB',0,value,kind,num))
        try:
            end=time.monotonic()+.5;node.wait(lambda:time.monotonic()>end)
            for n,v in [(0,0),(1,0),(2,-32767),(3,0),(4,0),(5,-32767),(6,0),(7,0)]:event(2,n,v)
            end=time.monotonic()+.3;node.wait(lambda:time.monotonic()>end)
            event(1,4,1);event(1,3,1)
            node.wait(lambda:SetMode.Request.WBC in node.requests)
            event(1,4,0);event(1,3,0);node.mode=WbcStatus.WBC
            event(2,1,-32767)
            node.wait(lambda:node.task is not None and node.task.base_velocity[0]>.95)
            event(2,2,32767);event(1,2,1)
            node.wait(lambda:node.grip==1)
            event(1,2,0);event(2,2,-32767);event(1,4,1);event(1,0,1)
            node.wait(lambda:SetMode.Request.HOLD in node.requests)
            event(1,4,0);event(1,0,0);node.mode=WbcStatus.HOLD
            end=time.monotonic()+.2;node.wait(lambda:time.monotonic()>end)
            event(1,4,1);event(1,0,1)
            node.wait(lambda:SetMode.Request.LIE in node.requests)
            print('ROS joystick mode, velocity and gripper-request mapping passed',flush=True)
        finally:
            process.terminate()
            try:process.wait(5)
            except subprocess.TimeoutExpired:process.kill();process.wait()
            os.close(fd)
    node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
