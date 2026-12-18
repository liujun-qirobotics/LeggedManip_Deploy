#!/usr/bin/env python3
"""ROS integration smoke test using a synthetic plant; not an Isaac physics test."""
import sys
import time
import subprocess
import os
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from legged_wbc_interfaces.msg import RobotState, TaskTarget, JointCommand, WbcStatus
from legged_wbc_interfaces.srv import SetMode

NAMES = [f'{leg}_{joint}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for joint in ('hip', 'thigh', 'calf')] + [f'joint{i}' for i in range(1, 7)]
class Test(Node):
    def __init__(self):
        super().__init__('wbc_integration_test')
        self.state = RobotState()
        self.state.joint_names = NAMES
        self.state.position = [0., .67, -1.3] * 4 + [0.] * 6
        self.state.base_quat_wxyz = [1., 0., 0., 0.]
        self.state.leg_valid = self.state.arm_valid = self.state.imu_valid = True
        self.pub = self.create_publisher(RobotState, 'wbc/robot_state', 1)
        self.task_pub = self.create_publisher(TaskTarget, 'wbc/task_target', 1)
        self.create_subscription(JointCommand, 'wbc/joint_command', self.command, 1)
        self.create_subscription(WbcStatus, 'wbc/status', self.status_cb, 1)
        self.client = self.create_client(SetMode, 'wbc/set_mode')
        self.status = None
        self.send_feedback = True
        self.task_active = False
        self.create_timer(.02, self.tick)
    def tick(self):
        if self.send_feedback:
            self.pub.publish(self.state)
        if self.task_active:
            task = TaskTarget()
            task.base_velocity = [0.8, 0., 0.]
            task.ee_pose = [.45, 0., .578, 1., 0., 0., 0.]
            self.task_pub.publish(task)
    def command(self, command):
        assert list(command.joint_names) == NAMES
        self.state.position = [float(x) for x in command.position]
    def status_cb(self, status):
        self.status = status
    def wait(self, cond, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.02)
            if cond(): return
        raise AssertionError(f'timed out; status={self.status}')
    def request(self, mode):
        req = SetMode.Request(); req.mode = mode
        future = self.client.call_async(req)
        self.wait(future.done, 3)
        response = future.result()
        assert response.queued, response.reason
        self.wait(lambda: self.status is not None and self.status.last_request_id == response.request_id, 3)
        assert self.status.last_request_accepted

def main():
    rclpy.init()
    process = subprocess.Popen([os.path.join(get_package_prefix('legged_wbc_controller'), 'lib/legged_wbc_controller/wbc_node'), '--ros-args', '-p', f'policy_config:={sys.argv[1]}'])
    node = Test()
    try:
        node.wait(lambda: node.client.service_is_ready() and node.status is not None and node.status.command_valid, 12)
        # A stable stand must be observed for 0.5 seconds.
        end = time.monotonic() + .8
        node.wait(lambda: time.monotonic() >= end, 2)
        node.request(SetMode.Request.WBC)
        node.wait(lambda: node.status.mode == WbcStatus.WBC, 8)
        node.task_active = True
        node.wait(lambda: node.status.applied_base_velocity[0] > .1, 4)
        node.task_active = False
        node.wait(lambda: abs(node.status.applied_base_velocity[0]) < .01, 4)
        node.task_active = True
        node.wait(lambda: node.status.applied_base_velocity[0] > .1, 4)
        node.task_active = False
        node.request(SetMode.Request.HOLD)
        node.wait(lambda: node.status.mode == WbcStatus.HOLD, 10)
        node.send_feedback = False
        node.wait(lambda: node.status.mode == WbcStatus.FAULT and not node.status.command_valid, 3)
        print('ROS 2 WBC integration: transition, velocity, hold and watchdog passed')
    finally:
        node.destroy_node(); rclpy.shutdown(); process.terminate()
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
if __name__ == '__main__': main()
