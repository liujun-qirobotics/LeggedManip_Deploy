"""Same-Stage camera rendering and bounded asynchronous ROS image publishing."""
from array import array
import collections
import threading
import time
from sensor_msgs.msg import Image, CameraInfo

class CameraStream:
    def __init__(self, node, cameras, width, height, fps, enable_depth):
        self.enable_depth = enable_depth
        self.node, self.cameras = node, cameras
        self.width, self.height = width, height
        self.pubs = {name: (node.create_publisher(Image, f'isaac/camera/{name}/rgb', 1),
                            node.create_publisher(Image, f'isaac/camera/{name}/depth', 1) if enable_depth else None,
                            node.create_publisher(CameraInfo, f'isaac/camera/{name}/camera_info', 1))
                     for name in cameras}
        self.matrices = {name: [float(x) for x in camera.data.intrinsic_matrices[0].cpu().numpy().reshape(-1)]
                         for name, camera in cameras.items()}
        self.frames = collections.deque(maxlen=1)
        self.cv = threading.Condition()
        self.stopping = False
        self.worker_error = None
        self.dropped = 0
        self.worker = threading.Thread(target=self._publish, name='camera-ros-publisher', daemon=True)
        self.worker.start()
        self.report, self.captured, self.render_sum, self.read_sum = time.monotonic(), 0, 0.0, 0.0
        self.last_slow = 0.0

    def capture(self, stamp, render_seconds):
        if self.worker_error is not None:
            return
        started = time.monotonic()
        images = []
        for name, camera in self.cameras.items():
            data = camera.data.output
            rgb = data['rgb'][0, :, :, :3].contiguous().cpu().numpy().tobytes()
            depth = data['distance_to_image_plane'][0, :, :, 0].contiguous().cpu().numpy().tobytes() if self.enable_depth else None
            images.append((name, rgb, depth))
        elapsed = time.monotonic() - started
        if render_seconds + elapsed > 0.05 and time.monotonic() - self.last_slow > 1.0:
            print(f'CAMERA_SLOW_CAPTURE render_ms={render_seconds*1000:.1f} read_ms={elapsed*1000:.1f}', flush=True)
            self.last_slow = time.monotonic()
        with self.cv:
            if self.frames:
                self.dropped += 1
            self.frames.append((stamp, images))
            self.cv.notify()
        self.captured += 1
        self.render_sum += render_seconds
        self.read_sum += elapsed
        now = time.monotonic()
        if now - self.report >= 5.0:
            print(f'CAMERA_CAPTURE fps={self.captured/(now-self.report):.2f} render_ms={self.render_sum*1000/self.captured:.1f} read_ms={self.read_sum*1000/self.captured:.1f} dropped={self.dropped}', flush=True)
            self.report, self.captured, self.render_sum, self.read_sum, self.dropped = now, 0, 0.0, 0.0, 0

    def _publish(self):
        try:
            self._publish_loop()
        except Exception as exc:
            with self.cv:
                self.worker_error = exc
            self.node.get_logger().error(f'Camera publisher stopped: {exc}')

    def _publish_loop(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.frames or self.stopping)
                if self.stopping:
                    return
                stamp, images = self.frames.pop()
                self.frames.clear()
            for name, rgb, depth in images:
                matrix = self.matrices[name]
                color = Image()
                color.header.stamp, color.header.frame_id = stamp, f'{name}_camera_optical_frame'
                color.height, color.width, color.encoding, color.step = self.height, self.width, 'rgb8', self.width * 3
                color.data = array('B', rgb)
                pubs = self.pubs[name]
                pubs[0].publish(color)
                if depth is not None:
                    depth_msg = Image()
                    depth_msg.header = color.header
                    depth_msg.height, depth_msg.width, depth_msg.encoding, depth_msg.step = self.height, self.width, '32FC1', self.width * 4
                    depth_msg.data = array('B', depth)
                    pubs[1].publish(depth_msg)
                info = CameraInfo()
                info.header, info.height, info.width, info.distortion_model = color.header, self.height, self.width, 'plumb_bob'
                info.k = matrix
                info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
                info.p = [matrix[0], 0., matrix[2], 0., 0., matrix[4], matrix[5], 0., 0., 0., 1., 0.]
                pubs[2].publish(info)

    def close(self):
        with self.cv:
            self.stopping = True
            self.cv.notify_all()
        self.worker.join(timeout=3.0)
        if self.worker.is_alive():
            self.node.get_logger().error('Camera publisher did not stop within 3 seconds')
