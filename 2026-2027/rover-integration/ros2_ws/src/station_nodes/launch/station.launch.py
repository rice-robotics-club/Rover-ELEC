"""Launch the command-station (laptop) node: command_pc_gateway."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='/dev/ttyUSB0',
            description='Serial port for RFD900x radio A',
        ),
        DeclareLaunchArgument(
            'baud',
            default_value='57600',
            description='Baud rate for RFD900x radio A',
        ),
        Node(
            package='station_nodes',
            executable='command_pc_gateway',
            name='command_pc_gateway',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
            }],
        ),
    ])
