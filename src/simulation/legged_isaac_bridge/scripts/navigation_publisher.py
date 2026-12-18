#!/usr/bin/python3
"""Static scene rolling lidar and rigidly mounted IMU for QiNav 2D."""
import argparse
import math
import os
from pathlib import Path
import select
import time

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from qinav_sensors import QiNavSensors
from navigation_stream import SAMPLE


class Scanner:
    def __init__(self, cfg, directory):
        nav = cfg['navigation']
        self.dt = float(cfg['physics_dt'])
        self.steps = round(1 / (self.dt * nav['scan_hz']))
        if self.steps < 2 or not math.isclose(self.steps*self.dt*nav['scan_hz'], 1.):
            raise ValueError('scan period must be an integral number of at least two physics steps')
        self.mount = np.array(nav['position_in_base_m'], dtype=float)
        self.pitch = Rotation.from_euler('y', nav['pitch_deg'], degrees=True).as_matrix()
        # Super LIO uses p_imu = p_lidar + t. IMU origin in lidar axes is -t.
        self.imu_arm = self.mount - self.pitch @ np.array([-.011, -.02329, .04412])
        self.scene = o3d.t.geometry.RaycastingScene(nthreads=2)
        self.scene.add_triangles(o3d.core.Tensor(np.load(directory/'vertices.npy')),
                                 o3d.core.Tensor(np.load(directory/'faces.npy')))
        # 360 azimuths x 16 elevations. Every sector has a distinct acquisition pose.
        az, el = np.meshgrid(np.deg2rad(np.arange(360)), np.deg2rad(np.linspace(-7, 52, 16)), indexing='ij')
        directions = np.stack((np.cos(az)*np.cos(el), np.sin(az)*np.cos(el), np.sin(el)), axis=-1)
        self.sectors = [sector.reshape(-1, 3) for sector in np.array_split(directions, self.steps)]
        if self.steps > 360:
            raise ValueError('too many sectors for the horizontal resolution')
        self.previous = None
        self.hits = None
        self.gaps = 0
        self.scene.cast_rays(o3d.core.Tensor([[0.,0.,0.,1.,0.,0.]], dtype=o3d.core.Dtype.Float32))

    def sample(self, values):
        step, ns, *state = values
        pos = np.array(state[:3])
        body = Rotation.from_quat(state[4:7]+[state[3]]).as_matrix()
        sensor = body @ self.pitch
        omega = np.array(state[10:13])
        velocity = state[7:10] + np.cross(omega, body @ self.imu_arm)
        imu = scan = None
        if self.previous is not None:
            last_step, last_velocity = self.previous
            if step == last_step + 1:
                force = (velocity-last_velocity)/self.dt + [0., 0., 9.81]
                imu = (ns, sensor.T @ omega, sensor.T @ force)
            else:
                self.gaps += 1
                self.hits = None  # never publish a partial sweep
        self.previous = (step, velocity)
        sector = (step-1) % self.steps
        if sector == 0:
            self.hits = []
        if self.hits is not None:
            local = self.sectors[sector]
            rays = np.empty((len(local), 6), dtype=np.float32)
            rays[:, :3] = pos + body @ self.mount
            rays[:, 3:] = local @ sensor.T
            dist = self.scene.cast_rays(o3d.core.Tensor(rays), nthreads=1)['t_hit'].numpy()
            indices = np.flatnonzero((dist > .5) & (dist < 60.))
            points = local[indices] * dist[indices, None]
            self.hits.extend((ns, x, y, z, 100, int(i % 16))
                             for i, (x, y, z) in zip(indices, points))
            if sector == self.steps-1 and self.hits and self.hits[-1][0] > self.hits[0][0]:
                scan = self.hits
        return imu, scan


def preview(hits):
    from qinav_sensors import stamp
    msg = PointCloud2()
    msg.header.frame_id = 'livox_frame'
    msg.header.stamp = stamp(hits[0][0])
    msg.height, msg.width = 1, len(hits)
    msg.fields = [PointField(name=key, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, key in enumerate(('x','y','z'))]
    msg.point_step, msg.row_step = 12, 12*len(hits)
    msg.data = np.asarray([p[1:4] for p in hits], dtype='<f4').tobytes()
    msg.is_dense = True
    return msg


def run(node, cfg, directory):
    while not (directory/'mesh.ready').exists():
        if not rclpy.ok():
            return
        time.sleep(.1)
    scanner = Scanner(cfg, directory)
    output = QiNavSensors(node)
    cloud = node.create_publisher(PointCloud2, '/isaac/navigation/points', qos_profile_sensor_data)
    with os.fdopen(os.open(directory/'samples', os.O_RDONLY | os.O_NONBLOCK), 'rb', buffering=0) as pipe:
        (directory/'reader.ready').touch()
        start = None
        scans = imus = points = 0
        while rclpy.ok():
            if not select.select([pipe], [], [], .25)[0]:
                continue
            packet = pipe.read(SAMPLE.size)
            if not packet:
                return
            values = SAMPLE.unpack(packet)
            if start is None:
                start = time.monotonic()
            imu, hits = scanner.sample(values)
            if imu is not None:
                output.publish_imu(*imu)
                imus += 1
            if hits is not None:
                output.publish_scan(hits)
                if cloud.get_subscription_count():
                    cloud.publish(preview(hits))
                scans += 1
                points += len(hits)
            elapsed = time.monotonic()-start
            if elapsed >= 5:
                node.get_logger().info(f'lidar={scans/elapsed:.2f} Hz imu={imus/elapsed:.2f} Hz '
                    f'points/scan={points/max(scans,1):.0f} gaps={scanner.gaps} '
                    f'lag_ms={(time.time_ns()-values[1])/1e6:.1f}')
                scans = imus = points = 0
                start = time.monotonic()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True, type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node('livox_lidar_publisher')
    try:
        run(node, yaml.safe_load(args.config.read_text()), Path(os.environ['LEGGED_SENSOR_DIR']))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
