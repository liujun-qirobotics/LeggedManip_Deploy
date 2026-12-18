#!/usr/bin/env python3
"""Observe both camera streams on an already running Isaac Sim instance."""
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

class Check(Node):
    def __init__(self):
        super().__init__('isaac_camera_check');self.frames={};self.infos={};self.transforms={}
        self.subscriptions_keep=[]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions_keep.append(self.create_subscription(TFMessage,'/tf_static',self.on_tf,qos))
        for name in ('head','wrist'):
            for channel in ('rgb','depth'):
                self.subscriptions_keep.append(self.create_subscription(Image,f'camera/{name}/{channel}',lambda m,n=name,c=channel:self.frames.__setitem__((n,c),m),1))
            self.subscriptions_keep.append(self.create_subscription(CameraInfo,f'camera/{name}/camera_info',lambda m,n=name:self.infos.__setitem__(n,m),1))
    def on_tf(self,msg):
        for t in msg.transforms:self.transforms[t.child_frame_id]=t

def main():
    rclpy.init();node=Check()
    try:
        until=time.monotonic()+90
        while time.monotonic()<until and (len(node.frames)<4 or len(node.infos)<2 or len(node.transforms)<2):rclpy.spin_once(node,timeout_sec=.1)
        assert len(node.frames)==4 and len(node.infos)==2, f'frames={list(node.frames)}, info={list(node.infos)}'
        assert node.transforms['head_camera_optical_frame'].header.frame_id=='base'
        assert node.transforms['wrist_camera_optical_frame'].header.frame_id=='end_effector'
        for (name,channel),frame in node.frames.items():
            assert (frame.width,frame.height)==(640,480)
            assert frame.encoding==('rgb8' if channel=='rgb' else '32FC1')
            assert len(frame.data)==frame.height*frame.step
        print('Camera RGB, depth, intrinsics and parent TF received for head and wrist',flush=True)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
