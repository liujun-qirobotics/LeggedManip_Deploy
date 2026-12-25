"""Offline checks on the actual building. No ROS graph or running simulator required."""
import math
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import yaml
from rclpy.serialization import serialize_message, deserialize_message

root = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(root/'src/simulation/legged_isaac_bridge/scripts'))
sys.path.insert(0, str(root/'simulator/isaac'))
from navigation_publisher import Scanner, preview
from navigation_stream import NavigationStream, SAMPLE
from qinav_sensors import lidar_message, imu_message

directory = Path(os.environ['LEGGED_SENSOR_DIR'])
cfg = yaml.safe_load((root/'simulator/config/isaac.yaml').read_text())
scanner = Scanner(cfg, directory)
os.mkfifo(directory/'samples')
stream = NavigationStream.__new__(NavigationStream)
stream.epoch = 1_700_000_000_000_000_000
stream.dt_ns = round(cfg['physics_dt'] * 1e9)
stream.scan_steps = scanner.steps
stream.pending_ns = 0
stream.dropped = 0
data = SimpleNamespace(root_link_pos_w=np.array([cfg['spawn_xyz']]),
    root_link_quat_w=np.array([[1.,0.,0.,0.]]), root_link_lin_vel_w=np.zeros((1,3)),
    root_link_ang_vel_w=np.zeros((1,3)))
scans = imus = 0
with open(directory/'samples', 'r+b', buffering=0) as pipe:
    stream.fd = os.open(directory/'samples', os.O_WRONLY | os.O_NONBLOCK)
    start = time.perf_counter()
    for step in range(1,201):
        stream.update(data, step)
        values = SAMPLE.unpack(pipe.read(SAMPLE.size))
        imu, hits = scanner.sample(values)
        if imu:
            imus += 1
            assert np.allclose(imu[1], 0)
            pitch = math.radians(cfg['navigation']['pitch_deg'])
            assert np.allclose(imu[2], [-9.81*math.sin(pitch), 0, 9.81*math.cos(pitch)])
            serialize_message(imu_message(*imu))
        if hits:
            scans += 1
            msg = lidar_message(hits)
            cloud = deserialize_message(serialize_message(msg), type(msg))
            assert cloud.point_num > 100 and cloud.points[-1].offset_time == (scanner.steps-1)*stream.dt_ns
            assert len(set(p.offset_time for p in cloud.points)) == scanner.steps
            assert all(.5 < math.hypot(p.x,p.y,p.z) < 60 for p in cloud.points)
            display = preview(hits)
            assert display.width == cloud.point_num and display.header == cloud.header
            serialize_message(display)
    print(f'{scans} scans, {imus} IMU, {cloud.point_num} hits/scan, {time.perf_counter()-start:.3f}s offline compute')
    assert scans == cfg['navigation']['scan_hz'] and imus == 199 and stream.dropped == 0
    data.root_link_lin_vel_w[0,0] = .005
    data.root_link_ang_vel_w[0,2] = .01
    stream.update(data, 201)
    imu, _ = scanner.sample(SAMPLE.unpack(pipe.read(SAMPLE.size)))
    assert np.allclose(scanner.pitch @ imu[1], [0,0,.01])
    assert np.allclose(scanner.pitch @ imu[2], [1,0,9.81] + np.cross([0,0,2], scanner.imu_arm))
    for step in range(203,241):
        stream.update(data,step)
        imu, hits = scanner.sample(SAMPLE.unpack(pipe.read(SAMPLE.size)))
        if step == 203:
            assert imu is None
        if step == 220:
            assert hits is None
    assert scanner.gaps == 1 and hits
    # Two stalls in one sweep must not corrupt per-point timing.
    base = stream.epoch
    for step in range(241,281):
        if step in (245, 257):
            stream.skip_backlog(.3)
        stream.update(data, step)
        values = SAMPLE.unpack(pipe.read(SAMPLE.size))
        imu, hits = scanner.sample(values)
        expected = base + step*stream.dt_ns + (600_000_000 if step >= 261 else 0)
        assert values[1] == imu[0] == expected
        if step in (260,280):
            assert hits[-1][0]-hits[0][0] == (scanner.steps-1)*stream.dt_ns
    assert stream.pending_ns == 0
    stream.close()
print('IMU lever arm, FIFO, scan timing and dropped-step recovery OK')

# Exercise the same producer/reader startup and shutdown as run_isaac.sh, without DDS.
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock, patch
import navigation_publisher as publisher

node = Mock()
lidar, inertial, rviz = Mock(), Mock(), Mock()
node.create_publisher.side_effect = [lidar, inertial, rviz]
rviz.get_subscription_count.return_value = 1
with patch.object(publisher.rclpy, 'ok', return_value=True), ThreadPoolExecutor(1) as pool:
    reader = pool.submit(publisher.run, node, cfg, directory)
    deadline = time.monotonic()+10
    while not (directory/'reader.ready').exists():
        if reader.done():
            reader.result()
            raise RuntimeError('reader exited before handshake')
        if time.monotonic() > deadline:
            raise TimeoutError('reader did not start')
        time.sleep(.01)
    with patch('navigation_stream.export_mesh'):
        writer = NavigationStream(None, cfg['navigation'], cfg['physics_dt'])
    try:
        for step in range(1, scanner.steps+1):
            writer.update(data, step)
            time.sleep(cfg['physics_dt'])
    finally:
        writer.close()
    reader.result(timeout=5)
assert writer.dropped == 0 and inertial.publish.call_count == scanner.steps-1
assert lidar.publish.call_count == rviz.publish.call_count == 1
print('Startup handshake, publisher loop and EOF shutdown OK (no ROS graph)')
