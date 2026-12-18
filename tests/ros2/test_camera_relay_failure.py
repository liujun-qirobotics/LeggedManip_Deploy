#!/usr/bin/env python3
"""Camera relay exit must not stop the physics or WBC processes."""
import os, signal, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from legged_wbc_interfaces.msg import WbcStatus

class Check(Node):
    def __init__(self):
        super().__init__('camera_relay_failure_check')
        self.status = None
        self.create_subscription(WbcStatus, 'wbc/status', lambda m: setattr(self, 'status', m), 1)
    def wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.02)
            if predicate(): return
        raise AssertionError(f'timed out: {self.status}')

def main():
    parent = int(os.environ['SIM_LAUNCH_PID'])
    rclpy.init(); node = Check()
    try:
        node.wait(lambda: node.status is not None and node.status.command_valid, 90)
        children = Path(f'/proc/{parent}/task/{parent}/children').read_text().split()
        matching = [int(p) for p in children if b'simulator/ros2/camera_publisher.py' in Path(f'/proc/{p}/cmdline').read_bytes()]
        assert len(matching) == 1, matching
        os.kill(matching[0], signal.SIGTERM)
        end = time.monotonic() + 2.0
        node.wait(lambda: time.monotonic() >= end, 5)
        assert node.status.feedback_fresh and node.status.command_valid and node.status.mode != WbcStatus.FAULT, node.status
        os.kill(parent, 0)
        print('CAMERA_RELAY_FAILURE_ISOLATED', flush=True)
    finally:
        node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
