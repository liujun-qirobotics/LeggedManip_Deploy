"""QiNav indoor mapping for the simulated Go2. Source scripts/setup_sim_env.sh first."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, filename, **args):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items())])


def generate_launch_description():
    if os.getenv('MANAGE_LIVOX_DRIVER') != 'false':
        raise RuntimeError('Run source scripts/setup_sim_env.sh before simulation mapping')
    return LaunchDescription([
        DeclareLaunchArgument('map_dir'),
        DeclareLaunchArgument('save_map', default_value='true'),
        include('cloud_preprocess', 'lidar.launch.py', robot_type='unitree_go2',
                enable_livox_transform='true'),
        include('super_lio', 'Livox_mid360.py', rviz='false', pub_map='true',
                save_map=LaunchConfiguration('save_map'), octomap='false',
                map_dir=LaunchConfiguration('map_dir')),
        # Registered points are in odom. Cast clearing rays from the lidar.
        # Floor in this scene is around -0.63 m in odom at Hold startup.
        include('octomap_server2', 'octomap_server_launch.py',
                frame_id='odom', base_frame_id='livox_frame',
                input_cloud_topic='/cloud_registered', resolution='0.1',
                occupancy_min_z='-0.38', occupancy_max_z='1.0'),
    ])
