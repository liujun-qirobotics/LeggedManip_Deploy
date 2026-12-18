"""QiNav 2D sensor output, using system ROS 2 and the Livox message SDK.

Inputs are acquisition times in one clock domain, not callback arrival times.
The simulator supplies coordinates in the moving lidar frame at each hit.
"""
import math

from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy


def stamp(ns):
    if not isinstance(ns, int) or not 0 <= ns < (2**31)*10**9:
        raise ValueError('expected a nonnegative ROS timestamp in integer nanoseconds')
    sec, nanosec = divmod(ns, 10**9)
    return Time(sec=sec, nanosec=nanosec)


def imu_message(ns, angular_velocity, specific_force):
    """Local IMU axes, rad/s and m/s². A level static IMU measures +g on Z."""
    msg = Imu()
    msg.header.stamp = stamp(ns)
    msg.header.frame_id = 'livox_frame'
    msg.orientation_covariance[0] = -1.
    for dest, values in ((msg.angular_velocity, angular_velocity),
                         (msg.linear_acceleration, specific_force)):
        if len(values) != 3 or not all(map(math.isfinite, values)):
            raise ValueError('invalid IMU vector')
        dest.x, dest.y, dest.z = map(float, values)
    return msg


def lidar_message(hits):
    """Ordered (absolute_ns, x, y, z, reflectivity, line) samples. No artificial deskew times."""
    msg = CustomMsg()
    msg.header.frame_id = 'livox_frame'
    last = None
    for ns, x, y, z, reflectivity, line in hits:
        if not isinstance(ns, int) or (last is not None and ns < last):
            raise ValueError('invalid or unordered laser acquisition timestamps')
        if last is None:
            msg.header.stamp = stamp(ns)
            msg.timebase = ns
        last = ns
        offset = ns - msg.timebase
        if offset >= 2**32 or not all(map(math.isfinite, (x, y, z))):
            raise ValueError('invalid laser offset or coordinates')
        if not (0 <= reflectivity <= 255 and 0 <= line <= 255):
            raise ValueError('invalid reflectivity or line')
        msg.points.append(CustomPoint(offset_time=offset, x=float(x), y=float(y), z=float(z),
                                      reflectivity=int(reflectivity), line=int(line), tag=0x10))
    if last is None or last == msg.timebase:
        raise ValueError('scan needs distinct measured acquisition times')
    msg.point_num = len(msg.points)
    return msg


class QiNavSensors:
    """Attach to a dedicated ROS process. Never publish localization or robot TF here."""
    def __init__(self, node):
        # QiNav livox_cloud_transformer requests Reliable, Super LIO accepts either.
        self.lidar = node.create_publisher(CustomMsg, '/livox/lidar', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.imu = node.create_publisher(Imu, '/livox/imu', QoSProfile(
            depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.last_scan = self.last_imu = -1

    def publish_scan(self, hits):
        msg = lidar_message(hits)
        if msg.timebase <= self.last_scan:
            raise ValueError('overlapping or stale scan')
        self.lidar.publish(msg)
        self.last_scan = msg.timebase + msg.points[-1].offset_time

    def publish_imu(self, ns, angular_velocity, specific_force):
        if ns <= self.last_imu:
            raise ValueError('stale IMU sample')
        self.imu.publish(imu_message(ns, angular_velocity, specific_force))
        self.last_imu = ns
