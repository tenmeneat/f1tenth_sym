"""Show a real car or a rosbag in the GUI. Never sends commands to the car."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = {'host': str, 'port': int, 'web_dir': str, 'pose_topic': str, 'scan_topic': str,
             'drive_topic': str, 'map_topic': str, 'base_frame': str, 'pose_frame': str,
             'odom_topic': str, 'command_topic': str,
             'cartographer_config': str}


def start(context):
    given = {name: LaunchConfiguration(name).perform(context) for name in OVERRIDES}
    overrides = {name: OVERRIDES[name](value) for name, value in given.items() if value}
    return [Node(package='f1tenth_sym', executable='watch', name='f1tenth_sym', output='screen',
                 parameters=[LaunchConfiguration('config').perform(context), overrides])]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('f1tenth_sym'), 'config', 'watch.yaml')
    return LaunchDescription(
        [DeclareLaunchArgument('config', default_value=config)]
        + [DeclareLaunchArgument(name, default_value='') for name in OVERRIDES]
        + [OpaqueFunction(function=start)])
