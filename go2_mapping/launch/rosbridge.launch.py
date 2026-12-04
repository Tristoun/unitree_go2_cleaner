"""Standalone rosbridge_websocket for Foxglove Studio (ROS 2 Foxy)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'),
        'launch',
        'rosbridge_websocket_launch.xml',
    )
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'port', default_value='9090',
            description='WebSocket port for Foxglove Rosbridge connection',
        ),
        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(rosbridge_launch),
            launch_arguments={
                'port': port,
                'max_message_size': '100000000',
                'unregister_timeout': '30.0',
            }.items(),
        ),
    ])
