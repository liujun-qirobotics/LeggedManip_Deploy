#!/usr/bin/env python3
"""Publish camera frames captured by the physics Stage and static mount TF."""
import argparse
import math
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import StaticTransformBroadcaster

class CameraPublisher(Node):
    def __init__(self, config):
        super().__init__('isaac_camera_publisher')
        self.pubs = []
        self.subs = []
        transforms = []
        for name in ('head', 'wrist'):
            if name == 'head' and not config[name].get('enabled', True):
                continue
            if name == 'wrist' and not config.get(name, {}).get('enabled', False):
                continue
            for suffix, msg_type in (('rgb', Image), ('depth', Image), ('camera_info', CameraInfo)):
                if suffix == "depth" and not config.get("depth", False):
                    continue
                pub = self.create_publisher(msg_type, f'camera/{name}/{suffix}', 1)
                self.pubs.append(pub)
                self.subs.append(self.create_subscription(msg_type, f'isaac/camera/{name}/{suffix}', lambda msg, p=pub: p.publish(msg), 1))
            mount = config[name]
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = mount['parent_frame']
            transform.child_frame_id = f'{name}_camera_optical_frame'
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, mount['position'])
            w, x, y, z = map(float, mount['quaternion_wxyz_ros'])
            norm = math.sqrt(w*w+x*x+y*y+z*z)
            if not math.isfinite(norm) or norm < 1e-6:
                raise ValueError(f'invalid quaternion for {name}')
            transform.transform.rotation.w = w / norm
            transform.transform.rotation.x = x / norm
            transform.transform.rotation.y = y / norm
            transform.transform.rotation.z = z / norm
            transforms.append(transform)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transforms)
        self.get_logger().info('Camera relay and static mount TF ready')

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--wrist-camera', action='store_true')
    parser.add_argument('--head-camera', action='store_true')
    args = parser.parse_args()
    with open(args.config, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)['cameras']
    if args.wrist_camera:
        config['head']['enabled'] = args.head_camera
        config['wrist']['enabled'] = config['depth'] = True
    rclpy.init()
    node = CameraPublisher(config)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
