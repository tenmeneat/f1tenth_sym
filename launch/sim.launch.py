"""Start the simulator. Arguments left empty fall back to the config file."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = {'map': str, 'num_agents': int, 'host': str, 'port': int, 'web_dir': str,
             'maps_dir': str, 'localization_topic': str, 'topics': str,
             'cartographer_config': str,
             'autostart': lambda v: v.lower() == 'true'}


def start(context):
    given = {name: LaunchConfiguration(name).perform(context) for name in OVERRIDES}
    overrides = {name: OVERRIDES[name](value) for name, value in given.items() if value}
    return [Node(package='f1tenth_sym', executable='sim', name='f1tenth_sym', output='screen',
                 parameters=[LaunchConfiguration('config').perform(context), overrides])]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('f1tenth_sym'), 'config', 'sim.yaml')
    return LaunchDescription(
        [DeclareLaunchArgument('config', default_value=config)]
        + [DeclareLaunchArgument(name, default_value='') for name in OVERRIDES]
        + [OpaqueFunction(function=start)])
