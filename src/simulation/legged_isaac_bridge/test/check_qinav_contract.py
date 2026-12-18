"""Read installed QiNav files and round-trip messages without starting ROS nodes."""
import sys
from pathlib import Path
import yaml
from rclpy.serialization import deserialize_message, serialize_message

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'src/simulation/legged_isaac_bridge/scripts'))
from qinav_sensors import imu_message, lidar_message

ws = Path(sys.argv[1]).resolve()


def installed(pkg, relative):
    return (ws / 'install' / pkg / 'share' / pkg / relative).read_text()


for pkg, rel, source in [
    ('nav2d_core', 'launch/mapping_stack.launch.py', 'nav2d_core'),
    ('nav2d_core', 'launch/localization_stack.launch.py', 'nav2d_core'),
    ('nav2d_core', 'launch/navigation_stack.launch.py', 'nav2d_core'),
    ('cloud_preprocess', 'launch/lidar.launch.py', 'slam/cloud_preprocess'),
    ('cloud_preprocess', 'config/base_link_mount.yaml', 'slam/cloud_preprocess'),
    ('super_lio', 'launch/Livox_mid360.py', 'slam/super_lio/super_lio'),
    ('super_lio', 'config/livox_360.yaml', 'slam/super_lio/super_lio'),
]:
    assert installed(pkg, rel) == (ws / 'src' / source / rel).read_text(), f'source/install differ: {pkg}/{rel}'
mount = yaml.safe_load(installed('cloud_preprocess', 'config/base_link_mount.yaml'))['unitree_go2']
lio = yaml.safe_load(installed('super_lio', 'config/livox_360.yaml'))['/**']['ros__parameters']
assert lio['lio.sensor.lidar_type'] == 1
assert lio['lio.ros.lidar_topic'] == '/livox/lidar' and lio['lio.ros.imu_topic'] == '/livox/imu'
assert [mount[k] for k in ('lidar_x','lidar_y','lidar_height','pitch_deg')] == [.1,0.,.6,19.]
assert lio['lio.extrinsic.lidar_imu'] == [-.011,-.02329,.04412,1,0,0,0,1,0,0,0,1]
print('QiNav 2D source/install and unitree_go2 sensor configuration OK')


def roundtrip(m):
    return deserialize_message(serialize_message(m), type(m))


t = 1_700_000_000_980_000_000
hits = [(t+i*5_000_000, 2., 0., .1, 100, i) for i in range(20)]
cloud = roundtrip(lidar_message(hits))
assert cloud.point_num == len(cloud.points) == 20
assert cloud.header.stamp.sec*10**9 + cloud.header.stamp.nanosec == cloud.timebase == t
assert [p.offset_time for p in cloud.points] == [i*5_000_000 for i in range(20)]
assert all(p.tag & 0x30 == 0x10 for p in cloud.points)
imu = roundtrip(imu_message(t, (0,0,0), (0,0,9.81)))
assert imu.header == cloud.header and imu.linear_acceleration.z == 9.81
for invalid in ([], hits[:1], hits[::-1], [hits[0],hits[0]], hits + [(t+2**32,1,2,3,4,5)]):
    try:
        lidar_message(invalid)
    except ValueError:
        continue
    raise AssertionError('invalid timestamps accepted')
print('Livox CustomMsg + Imu serialization and timestamp checks OK (offline)')

from unittest.mock import Mock
from qinav_sensors import QiNavSensors
from rclpy.qos import ReliabilityPolicy

node = Mock()
node.create_publisher.side_effect = [Mock(), Mock()]
output = QiNavSensors(node)
assert [call.args[1] for call in node.create_publisher.call_args_list] == ['/livox/lidar', '/livox/imu']
lidar_qos, imu_qos = [call.args[2] for call in node.create_publisher.call_args_list]
assert lidar_qos.reliability == ReliabilityPolicy.RELIABLE
assert imu_qos.reliability == ReliabilityPolicy.BEST_EFFORT
output.publish_scan(hits)
output.publish_imu(t, (0,0,0), (0,0,9.81))
for duplicate in (lambda: output.publish_scan(hits), lambda: output.publish_imu(t, (0,0,0), (0,0,9.81))):
    try:
        duplicate()
    except ValueError:
        continue
    raise AssertionError('duplicate data accepted')
output.lidar.publish.assert_called_once()
output.imu.publish.assert_called_once()
print('Topic, QoS and duplicate checks OK (mock publisher)')
