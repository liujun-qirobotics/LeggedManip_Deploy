#!/usr/bin/env python3
"""One reliable RGB subscription, one bounded FFmpeg pipe."""
import os
import select
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class Streamer(Node):
    def __init__(self):
        super().__init__('camera_streamer')
        param = lambda key, default: self.declare_parameter(key, default).value
        topic = param('topic', '/camera/head/rgb')
        server = param('server', '')
        stream = param('stream', '')
        if not server.startswith('rtmp://') or not stream:
            raise ValueError('Set server and stream via streamer.yaml')
        self.url = server.rstrip('/') + '/' + stream
        self.fps = param('fps', 30)
        self.bitrate = param('bitrate', '2000k')
        self.encoder = param('encoder', 'auto')
        if self.encoder == 'auto':
            probe = subprocess.run(['ffmpeg', '-loglevel', 'error', '-f', 'lavfi', '-i',
                                    'color=size=640x480', '-frames:v', '1', '-c:v',
                                    'h264_nvenc', '-f', 'null', '-'], timeout=10)
            self.encoder = 'libx264' if probe.returncode else 'h264_nvenc'
        if self.encoder not in ('h264_nvenc', 'libx264') or self.fps <= 0:
            raise ValueError('Invalid encoder or fps')
        self.proc = None
        self.retry = self.last = 0.
        self.report = time.monotonic()
        self.sent = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, topic, self.frame, qos)
        self.create_timer(.5, self.watch)
        self.get_logger().info(f'Waiting for {topic}, encoder={self.encoder}, stream={stream}')

    def start(self, size):
        self.size = size
        options = (['-preset', 'p2', '-tune', 'll', '-zerolatency', '1']
                   if self.encoder == 'h264_nvenc' else
                   ['-preset', 'ultrafast', '-tune', 'zerolatency'])
        cmd = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'rawvideo',
               '-pixel_format', 'rgb24', '-video_size', size, '-framerate', str(self.fps),
               '-i', 'pipe:0', '-an', '-c:v',
               self.encoder, *options, '-pix_fmt', 'yuv420p', '-bf', '0', '-g', str(self.fps),
               '-b:v', self.bitrate, '-rw_timeout', '3000000',
               '-f', 'flv', '-flvflags', 'no_duration_filesize', self.url]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, bufsize=0)
        os.set_blocking(self.proc.stdin.fileno(), False)
        self.get_logger().info(f'Starting FFmpeg {size}')

    def stop(self):
        if self.proc is None:
            return
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.proc = None

    def failed(self, reason):
        self.stop()
        self.retry = time.monotonic() + 2
        self.get_logger().warning(f'{reason}, retry in 2s when frames arrive')

    def watch(self):
        now = time.monotonic()
        if self.proc and self.proc.poll() is not None:
            self.failed('Encoder exited')
        elif self.proc and now - self.last > 3:
            self.get_logger().warning('No new image for 3s, closing stream')
            self.stop()
        if now - self.report >= 5:
            self.get_logger().info(f'FFmpeg input {self.sent/(now-self.report):.1f} fps')
            self.report, self.sent = now, 0

    def frame(self, msg):
        if time.monotonic() < self.retry:
            return
        if (msg.encoding != 'rgb8' or msg.step != msg.width * 3 or
                len(msg.data) != msg.step * msg.height or msg.width % 2 or msg.height % 2):
            self.get_logger().error('Expected packed rgb8 with even dimensions', throttle_duration_sec=5.)
            return
        size = f'{msg.width}x{msg.height}'
        try:
            if self.proc and size != self.size:
                self.stop()
            if not self.proc:
                self.start(size)
            fd = self.proc.stdin.fileno()
            data = memoryview(msg.data)
            deadline = time.monotonic() + 2
            while data:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not select.select([], [fd], [], remaining)[1]:
                    raise TimeoutError('Encoder pipe stalled')
                data = data[os.write(fd, data):]
            self.sent += 1
            self.last = time.monotonic()
        except OSError as exc:
            self.failed(str(exc))


if __name__ == '__main__':
    rclpy.init()
    node = Streamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
