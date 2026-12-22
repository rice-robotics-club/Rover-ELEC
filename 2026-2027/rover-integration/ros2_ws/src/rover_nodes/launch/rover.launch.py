"""Launch the on-rover (Jetson) nodes: rover_gateway, manual_drive, and master_spi."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='/dev/ttyTHS1',
            description='Serial port for RFD900x radio B',
        ),
        DeclareLaunchArgument(
            'baud',
            default_value='57600',
            description='Baud rate for RFD900x radio B',
        ),
        DeclareLaunchArgument(
            'speed_scale',
            default_value='0.5',
            description='Drive speed multiplier in 0..1 for manual_drive',
        ),
        Node(
            package='rover_nodes',
            executable='rover_gateway',
            name='rover_gateway',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
            }],
        ),
        Node(
            package='rover_nodes',
            executable='manual_drive',
            name='manual_drive',
            parameters=[{
                'speed_scale': ParameterValue(LaunchConfiguration('speed_scale'), value_type=float),
            }],
        ),
        Node(
            package='rover_nodes',
            executable='master_spi',
            name='master_spi',
        ),
    ])
