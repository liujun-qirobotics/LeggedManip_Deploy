#!/usr/bin/env python3
"""Read-only GG-CNN preview for registered wrist RGB-D."""
import argparse
from array import array
import json
import time
from pathlib import Path

import message_filters
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import cv2
import numpy as np
import torch
from inference import Detector
from grasp_images import GraspImages


def pixels(msg, dtype, channels):
    item = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
    row = msg.width * channels * item.itemsize
    if msg.step < row or len(msg.data) != msg.height * msg.step:
        raise ValueError('invalid image stride')
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return data[:, :row].copy().view(item).reshape(msg.height, msg.width, channels)


class Preview(Node):
    def __init__(self, detector):
        super().__init__('ggcnn_preview')
        self.detector = detector
        self.images = GraspImages("ggcnn_results", self.get_logger())
        self.debug = self.create_publisher(Image, 'ggcnn/debug_image', 1)
        self.report = self.create_publisher(String, 'ggcnn/candidate', 1)
        self.inputs = [message_filters.Subscriber(self, cls, 'camera/wrist/'+topic,
                                                   qos_profile=5)
                       for cls, topic in ((Image,'rgb'),(Image,'depth'),(CameraInfo,'camera_info'))]
        self.sync = message_filters.TimeSynchronizer(self.inputs, 5)
        self.sync.registerCallback(self.receive)
        self.latest = None
        self.next_log = 0.
        self.last_frame = time.monotonic()
        self.preview_label = detector.label
        self.mode = 'grasp'
        self.request_id = ''
        self.create_subscription(String, 'ggcnn/target', self.select,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.1, self.tick)
        self.get_logger().info('Ready for GraspObject requests')

    def select(self, msg):
        try:
            target = json.loads(msg.data)
            token = target['request_id']
            label = target['label'] if token else self.preview_label
            if not isinstance(token, str) or (token and not isinstance(label, str)):
                raise ValueError('invalid target')
            mode = target.get('mode', 'grasp')
            if mode not in ('locate', 'grasp'):
                raise ValueError('invalid observation mode')
            limit = float(target.get('roll_limit_rad', np.pi/2))
            if not 0 < limit <= np.pi/2:
                raise ValueError('invalid roll limit')
            confidence = float(target.get('grasp_confidence', .20))
            if not 0 < confidence <= 1:
                raise ValueError('invalid grasp_confidence')
            self.detector.select(label)
            self.detector.grasp_confidence = confidence
            self.detector.roll_limit = limit
            self.mode = mode
        except (KeyError, ValueError, TypeError) as exc:
            self.get_logger().warning(f'Invalid GG-CNN target: {exc}')
            return
        self.latest = None
        if token != self.request_id:
            self.images.finish()
        self.request_id = token
        self.get_logger().info(f'GG-CNN label={label} request={token or "idle"}')

    def receive(self, *msgs):
        self.latest = msgs
        self.last_frame = time.monotonic()

    def tick(self):
        if self.detector.label is None:
            return
        if self.latest is None:
            if time.monotonic()-self.last_frame > 2.:
                self.publish_result({'reason': 'no_synced_wrist_frames'})
            return
        color, depth, info = self.latest
        self.latest = None
        ts = color.header.stamp
        tag = dict(stamp_ns=ts.sec*10**9+ts.nanosec, frame=color.header.frame_id)
        if abs(self.get_clock().now().nanoseconds-tag['stamp_ns']) > 500000000:
            self.publish_result(dict(tag, reason='stale_frame'))
            return
        if (color.encoding != 'rgb8' or depth.encoding not in ('32FC1','16UC1')
                or any((m.width,m.height,m.header.frame_id) != (640,480,tag['frame'])
                       for m in (color,depth,info)) or not np.isfinite(info.k).all()
                or min(info.k[0], info.k[4]) <= 0):
            self.publish_result(dict(tag, reason='invalid_registered_rgbd'))
            return
        rgb = pixels(color, 'u1', 3)
        z = pixels(depth, 'f4' if depth.encoding=='32FC1' else 'u2', 1)[:,:,0].astype('f4')
        if depth.encoding == '16UC1':
            z *= .001
        overlay, result = self.detector.detect(rgb, z, info.k, locate=self.mode == "locate")
        text = result['reason']
        if 'score' in result:
            text = (f"{result['label']} Q={result['score']:.2f} "
                    f"gap={result['opening_m']*1000:.1f}mm "
                    f"dRoll={np.degrees(result['delta_roll_rad']):+.1f}deg")
        cv2.rectangle(overlay, (0,0), (639,34), (16,23,33), -1)
        cv2.putText(overlay,text,(10,24),cv2.FONT_HERSHEY_SIMPLEX,.61,(230,245,255),1,cv2.LINE_AA)
        self.debug.publish(Image(header=color.header, width=640, height=480, encoding='rgb8',
                                 step=1920, data=array('B',overlay.tobytes())))
        record = dict(tag, **result)
        self.publish_result(record)
        if self.request_id:
            self.images.remember(rgb, self.detector.segmentation, overlay, record)

    def publish_result(self, result):
        result.update(mode=self.mode, request_id=self.request_id, label=self.detector.label)
        payload = json.dumps(result, allow_nan=False)
        self.report.publish(String(data=payload))
        if time.monotonic() >= self.next_log:
            self.get_logger().info(payload)
            self.next_log = time.monotonic()+1.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--weights', required=True, type=Path)
    parser.add_argument('--label', default=None, help='optional idle preview class')
    parser.add_argument('--device', default='cpu')
    args, ros = parser.parse_known_args()
    torch.set_num_threads(3)
    cv2.setNumThreads(1)
    detector = Detector(args.weights, args.label, args.device)
    rclpy.init(args=ros)
    node = Preview(detector)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.images.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
