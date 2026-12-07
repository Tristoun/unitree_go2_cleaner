"""Go2 + Hesai XT16 online mapping with slam_toolbox (no Nav2)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('go2_mapping')
    slam_params = os.path.join(pkg, 'config', 'mapper_params_online_async.yaml')
    p2l_params = os.path.join(pkg, 'config', 'pointcloud_to_laserscan.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'mapping.rviz')
    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'),
        'launch',
        'rosbridge_websocket_launch.xml',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_hesai = LaunchConfiguration('use_hesai')
    use_rviz = LaunchConfiguration('use_rviz')
    use_cloud_to_scan = LaunchConfiguration('use_cloud_to_scan')
    use_rosbridge = LaunchConfiguration('use_rosbridge')
    rosbridge_port = LaunchConfiguration('rosbridge_port')

    # Extrinsic base_link -> hesai_lidar
    # static_transform_publisher expects: x y z yaw pitch roll (not rpy)
    # XT16 on this Go2 is 180° vs body +X (Hesai +X pointed backward)
    lidar_xyz = ['0.15', '0.0', '0.12']
    lidar_yaw = '3.14159265359'
    lidar_pitch = '0'
    lidar_roll = '0'

    # Driver node only (avoid Hesai start.py which also opens its own RViz)
    hesai_node = Node(
        package='hesai_ros_driver',
        executable='hesai_ros_driver_node',
        name='hesai_ros_driver_node',
        output='screen',
        condition=IfCondition(use_hesai),
    )

    odom_tf = Node(
        package='go2_mapping',
        executable='odom_to_tf',
        name='odom_to_tf',
        output='screen',
        parameters=[{
            'odom_topic': '/utlidar/robot_odom',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'publish_odom_topic': '/odom',
            'flatten_to_2d': True,
            # Match scan stamps (Hesai device time is skewed vs ROS clock)
            'stamp_with_now': True,
            'use_sim_time': use_sim_time,
        }],
    )

    static_lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_hesai_tf',
        output='screen',
        arguments=[
            lidar_xyz[0], lidar_xyz[1], lidar_xyz[2],
            lidar_yaw, lidar_pitch, lidar_roll,
            'base_link', 'hesai_lidar',
        ],
    )

    pointcloud_to_laserscan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[p2l_params, {'use_sim_time': use_sim_time}],
        remappings=[
            ('cloud_in', '/lidar_points'),
            ('scan', '/scan'),
        ],
        condition=UnlessCondition(use_cloud_to_scan),
    )

    cloud_to_scan = Node(
        package='go2_mapping',
        executable='cloud_to_scan',
        name='cloud_to_scan',
        output='screen',
        parameters=[{
            'cloud_topic': '/lidar_points',
            'scan_topic': '/scan',
            'odom_topic': '/utlidar/robot_odom',
            'output_frame': 'base_link',
            'offset_x': float(lidar_xyz[0]),
            'offset_y': float(lidar_xyz[1]),
            'offset_z': float(lidar_xyz[2]),
            'yaw_offset': float(lidar_yaw),
            'min_height': 0.05,
            'max_height': 0.22,
            'range_min': 0.60,
            'range_max': 8.0,
            'min_period': 0.15,
            'max_yaw_rate': 0.7,
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(use_cloud_to_scan),
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            slam_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    # Includes rosbridge_websocket + rosapi (Foxglove "Rosbridge" connection)
    # Keep max_message_size moderate so a /lidar_points subscribe cannot freeze the Jetson.
    rosbridge = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(rosbridge_launch),
        launch_arguments={
            'port': rosbridge_port,
            'max_message_size': '5000000',
            'unregister_timeout': '30.0',
            'delay_between_messages': '0',
        }.items(),
        condition=IfCondition(use_rosbridge),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (sim)',
        ),
        DeclareLaunchArgument(
            'use_hesai', default_value='true',
            description='Start hesai_ros_driver for XT16',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Open RViz (prefer Foxglove + rosbridge)',
        ),
        DeclareLaunchArgument(
            'use_cloud_to_scan', default_value='true',
            description='Use Python height-slice converter (recommended; system pointcloud_to_laserscan can segfault on XT16)',
        ),
        DeclareLaunchArgument(
            'use_rosbridge', default_value='true',
            description='Start rosbridge_websocket for Foxglove Studio',
        ),
        DeclareLaunchArgument(
            'rosbridge_port', default_value='9090',
            description='WebSocket port for rosbridge',
        ),
        hesai_node,
        odom_tf,
        static_lidar_tf,
        pointcloud_to_laserscan,
        cloud_to_scan,
        slam,
        rviz,
        rosbridge,
    ])
