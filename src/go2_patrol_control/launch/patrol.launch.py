"""Go2 path follower: odom/sport on eth0 DDS domain 0, path from host via UDP."""

import os

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def _ros_library_path():
    prefer = os.path.expanduser("~/cyclonedds_ws/install/cyclonedds/lib")
    kept = []
    for entry in os.environ.get("LD_LIBRARY_PATH", "").split(":"):
        if not entry:
            continue
        norm = os.path.normpath(entry)
        if norm in ("/usr/local/lib", os.path.normpath(prefer)):
            continue
        kept.append(entry)
    return prefer + ((":" + ":".join(kept)) if kept else "")


def generate_launch_description():
    # eth0 only: Unitree odom/sport. Path arrives on UDP :5006 (wlan0 IP stack).
    eth_xml = os.path.expanduser("~/cyclonedds_ws/cyclonedds.xml")
    return LaunchDescription([
        SetEnvironmentVariable("LD_LIBRARY_PATH", _ros_library_path()),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", eth_xml),
        Node(
            package="go2_patrol_control",
            executable="path_follower",
            name="go2_path_follower",
            output="screen",
            parameters=[{
                "path_udp_port": 5006,
                "gui_host": "192.168.23.74",
                "gui_udp_port": 5005,
                "odom_topic": "/utlidar/robot_odom",
                "auto_stand": True,
                "ignore_frame_mismatch": True,
                "start_at_nearest": False,
                "apply_waypoint_yaw": False,
                "max_waypoint_dist": 30.0,
                "pos_tol": 0.20,
                "max_vx": 0.6,
                "goal_max_vx": 0.45,
                "goal_max_vy": 0.35,
                "goal_max_vz": 0.8,
                "turn_first": 0.35,
                "kp_lin": 1.2,
                "kp_ang": 1.8,
            }],
        ),
    ])
