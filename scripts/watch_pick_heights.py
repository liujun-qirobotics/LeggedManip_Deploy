#!/usr/bin/env python3
"""Passive Isaac diagnostics for the default three-object workflow."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Heights(Node):
    def __init__(self):
        super().__init__('watch_pick_heights')
        self.reference = {}
        self.peak = {}
        self.last_print = 0.
        self.create_subscription(String, '/isaac/object_positions', self.observe, 5)

    def observe(self, msg):
        positions = json.loads(msg.data)
        lines = []
        for name, xyz in positions.items():
            if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                continue
            start = self.reference.setdefault(name, xyz)
            dz = 1000*(xyz[2]-start[2])
            self.peak[name] = max(self.peak.get(name, 0.), dz)
            xy = 1000*math.dist(xyz[:2], start[:2])
            lines.append(f'{name}  ΔZ {dz:+5.0f}  峰值 {self.peak[name]:4.0f}  XY偏移 {xy:4.0f}')
        now = time.monotonic()
        if now-self.last_print >= 1.:
            print('  |  '.join(lines), flush=True)
            self.last_print = now


def main():
    rclpy.init()
    node = Heights()
    print('等待 Isaac 物体位置。单位 mm，以启动后的首帧为基准。', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
