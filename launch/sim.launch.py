"""Start the unmodified f1tenth_gym_ros simulation together with the web backend."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, name, args):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={k: LaunchConfiguration(k) for k in args}.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='sim.yaml'),
        DeclareLaunchArgument('num_agent', default_value=''),
        DeclareLaunchArgument('open_foxglove', default_value='false'),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('web_dir', default_value=''),
        include('f1tenth_gym_ros', 'gym_bridge_launch.py', ['config', 'num_agent', 'open_foxglove']),
        include('f1tenth_web_bridge', 'bridge.launch.py', ['host', 'port', 'web_dir']),
    ])
