"""D1 arm: DDS client on eth0 plus a ROS 2 Foxy bridge."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _ros_library_path():
    # cyclonedds.xml needs CycloneDDS 0.10 (the <Interfaces> tag).
    # /usr/local/lib/libddsc.so is a different build and makes rclpy abort.
    # The C++ arm client keeps the SDK copy via RPATH.
    prefer = os.path.expanduser("~/cyclonedds_ws/install/cyclonedds/lib")
    kept = []
    for entry in os.environ.get("LD_LIBRARY_PATH", "").split(":"):
        if not entry:
            continue
        norm = os.path.normpath(entry)
        if norm in ("/usr/local/lib", os.path.normpath(prefer)):
            continue
        kept.append(entry)
    return prefer + ":" + ":".join(kept)


def generate_launch_description():
    iface = LaunchConfiguration("iface")
    return LaunchDescription([
        SetEnvironmentVariable("LD_LIBRARY_PATH", _ros_library_path()),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        DeclareLaunchArgument("iface", default_value="eth0"),
        Node(
            package="d1_arm",
            executable="d1",
            arguments=["serve", "--iface", iface],
            output="screen",
        ),
        Node(
            package="d1_arm",
            executable="d1_bridge.py",
            parameters=[{"port": 5591}],
            output="screen",
        ),
    ])
