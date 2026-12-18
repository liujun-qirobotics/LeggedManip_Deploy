#!/usr/bin/env python3
"""Exercise independent Isaac gripper joints using the public ROS interface."""
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8

class Check(Node):
    def __init__(self):
        super().__init__('isaac_gripper_check')
        self.state = None
        self.pub = self.create_publisher(Int8, '/wbc/gripper_request', 1)
        self.create_subscription(JointState, '/wbc/gripper_state', self.receive, 1)
    def receive(self, msg):
        self.state = dict(zip(msg.name, msg.position))
    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if condition(): return
        raise AssertionError(f'gripper timeout; state={self.state}')
    def command(self, value, condition):
        # Repeat briefly to allow DDS discovery, then wait on physical state.
        for _ in range(10):
            msg = Int8(); msg.data = value; self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=.03)
        self.wait(condition, 12)
        print(f'gripper command {value}: {self.state}', flush=True)

def main():
    rclpy.init(); node = Check()
    try:
        node.wait(lambda: node.state is not None, 90)
        node.command(1, lambda: node.state['finger_joint1'] > .022 and node.state['finger_joint2'] < -.022)
        node.command(-1, lambda: node.state['finger_joint1'] < .002 and node.state['finger_joint2'] > -.002)
        print('ISAAC_GRIPPER_PASS', flush=True)
    finally:
        node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
