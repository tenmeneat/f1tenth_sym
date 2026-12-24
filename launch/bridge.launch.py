"""Start only the web backend, next to an already running f1tenth_gym_ros."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1',
                              description='Bind address. 0.0.0.0 exposes sim control to the network.'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('web_dir', default_value='',
                              description='Directory with the built GUI. Empty uses the packaged web/.'),
        Node(
            package='f1tenth_web_bridge',
            executable='web_bridge',
            name='web_bridge',
            output='screen',
            parameters=[{
                'host': ParameterValue(LaunchConfiguration('host'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'web_dir': ParameterValue(LaunchConfiguration('web_dir'), value_type=str),
            }],
        ),
    ])
