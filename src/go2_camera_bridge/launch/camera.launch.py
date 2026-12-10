"""D435i JPEG UDP bridge → host PC (color + raw depth; colormap off by default)."""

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
    eth_xml = os.path.expanduser("~/cyclonedds_ws/cyclonedds.xml")
    return LaunchDescription([
        SetEnvironmentVariable("LD_LIBRARY_PATH", _ros_library_path()),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", eth_xml),
        Node(
            package="go2_camera_bridge",
            executable="camera_bridge",
            name="go2_camera_bridge",
            output="screen",
            parameters=[{
                "pc_ip": "10.31.59.183",
                "udp_port": 5007,
                "depth_udp_port": 5008,
                "depth_raw_port": 5009,
                "enable_depth": False,
                "enable_raw_depth": True,
                "width": 640,
                "height": 480,
                "fps": 15,
                "jpeg_quality": 50,
                "depth_jpeg_quality": 40,
                "depth_raw_scale": 0.5,
                "depth_raw_stride": 5,
                "chunk_size": 1400,
                "intrinsics_period": 1.0,
            }],
        ),
    ])
