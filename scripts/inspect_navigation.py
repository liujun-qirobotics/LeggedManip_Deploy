"""Observe a running simulator for 10 s with no actuation or QiNav dependency."""
import math
import statistics
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg
from legged_wbc_interfaces.msg import WbcStatus


def measure(node):
    arrivals = {'lidar': [], 'imu': [], 'wbc': []}
    previous = {}
    errors = set()
    counts, forces, lag = [], [], []

    def record(key, msg):
        arrivals[key].append(time.monotonic())
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if stamp <= previous.get(key, -1):
            errors.add(key + ' non-increasing timestamp')
        previous[key] = stamp
        if msg.header.frame_id != 'livox_frame':
            errors.add(key + ' unexpected frame')
        return stamp

    def lidar(msg):
        stamp = record('lidar', msg)
        counts.append(msg.point_num)
        if not msg.points or len(msg.points) != msg.point_num or stamp != msg.timebase:
            errors.add('invalid scan size or timebase')
            return
        times = [p.offset_time for p in msg.points]
        if times[0] != 0 or times[-1] == 0 or any(a > b for a,b in zip(times, times[1:])):
            errors.add('invalid point offsets')
        lag.append((time.time_ns() - stamp - times[-1])/1e6)

    def imu(msg):
        record('imu', msg)
        a, w = msg.linear_acceleration, msg.angular_velocity
        if not all(math.isfinite(v) for v in (a.x,a.y,a.z,w.x,w.y,w.z)):
            errors.add('nonfinite IMU')
        forces.append(math.hypot(a.x,a.y,a.z))

    def status(msg):
        arrivals['wbc'].append(time.monotonic())
        if not msg.feedback_fresh or not msg.command_valid or msg.mode == WbcStatus.FAULT:
            errors.add('WBC feedback/command invalid or fault')

    for kind, topic, callback in [(CustomMsg,'/livox/lidar',lidar), (Imu,'/livox/imu',imu),
                                  (WbcStatus,'/wbc/status',status)]:
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)
    deadline = time.monotonic()+5
    while not all(arrivals.values()) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    for samples in arrivals.values():
        samples.clear()
    counts.clear()
    forces.clear()
    lag.clear()
    start = time.monotonic()
    while time.monotonic()-start < 10:
        rclpy.spin_once(node, timeout_sec=.1)
    end = time.monotonic()
    for key, samples in arrivals.items():
        gaps = [b-a for a,b in zip([start]+samples, samples+[end])]
        print(f'{key}: {len(samples)/(end-start):.2f} Hz, max receive gap {1000*max(gaps):.1f} ms')
        if len(samples) < 2:
            errors.add(key + ' missing')
    if counts and lag:
        print(f'mean points/scan={statistics.mean(counts):.0f}, scan end age {lag[0]:.1f} -> {lag[-1]:.1f} ms')
    if forces:
        print(f'median specific force={statistics.median(forces):.3f} m/s²')
    if errors:
        raise SystemExit('; '.join(sorted(errors)))


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('inspect_navigation')
    try:
        measure(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
