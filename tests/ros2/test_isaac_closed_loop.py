#!/usr/bin/env python3
"""Run against a separately started Isaac simulation; assert actual physical movement."""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from legged_wbc_interfaces.msg import WbcStatus, TaskTarget
from legged_wbc_interfaces.srv import SetMode

class Check(Node):
    def __init__(self):
        super().__init__('isaac_closed_loop_check')
        self.status = self.pose = None
        self.create_subscription(WbcStatus, 'wbc/status', lambda m: setattr(self, 'status', m), 1)
        self.create_subscription(PoseStamped, 'isaac/base_pose', lambda m: setattr(self, 'pose', m), 1)
        self.pub = self.create_publisher(TaskTarget, 'wbc/task_target', 1)
        self.client = self.create_client(SetMode, 'wbc/set_mode')
    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.02)
            if self.status is not None and self.status.mode == WbcStatus.FAULT:
                raise AssertionError(f'WBC fault: {self.status}')
            if condition(): return
        raise AssertionError(f'Timeout: status={self.status}, pose={self.pose}')
    def request(self, mode):
        req=SetMode.Request();req.mode=mode
        future=self.client.call_async(req)
        self.wait(future.done, 5)
        response=future.result(); assert response.queued, response.reason
        self.wait(lambda: self.status and self.status.last_request_id == response.request_id, 5)
        assert self.status.last_request_accepted, self.status

def main():
    rclpy.init(); n=Check()
    try:
        n.wait(lambda: n.client.service_is_ready() and n.status is not None and n.status.command_valid and n.pose is not None, 90)
        end=time.monotonic()+2.0;n.wait(lambda: time.monotonic() >= end,4)
        print('Before WBC:',n.pose.pose.position,flush=True)
        n.request(SetMode.Request.WBC)
        n.wait(lambda: n.status.mode==WbcStatus.WBC,15)
        p0=n.pose.pose.position; x0,y0,z0=p0.x,p0.y,p0.z
        print('WBC started:',x0,y0,z0,'ee_z',n.status.applied_ee_pose[2],flush=True)
        end=time.monotonic()+4
        while time.monotonic()<end:
            cmd=TaskTarget();cmd.base_velocity=[0.5,0.,0.];cmd.ee_pose=[.45,0.,.578-1.42953968,1.,0.,0.,0.];n.pub.publish(cmd)
            n.wait(lambda: True,1)
            time.sleep(.02)
        p=n.pose.pose.position
        displacement=math.hypot(p.x-x0,p.y-y0)
        print(f'WBC movement: dx={p.x-x0:.3f} dy={p.y-y0:.3f} dz={p.z-z0:.3f}',flush=True)
        assert displacement > .1, 'robot did not travel at least 0.1 m'
        assert p.z > -1.3, 'robot base is too low'
        n.request(SetMode.Request.HOLD)
        n.wait(lambda: n.status.mode==WbcStatus.HOLD,15)
        print('ISAAC_CLOSED_LOOP_PASS',flush=True)
    finally:
        n.destroy_node();rclpy.shutdown()
if __name__=='__main__': main()
