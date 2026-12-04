"""Jetson — bringup Go2 (caméra + bras D1 + approche pick).

Active / coupe chaque bloc via les flags ENABLE_* en tête de fichier,
ou en CLI :

  ros2 launch go2_bringup robot.launch.py enable_pick:=false
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------------------
# Flags — True/False (string) : commente mentalement / bascule ici
# ---------------------------------------------------------------------------
ENABLE_CAMERA = "true"   # D435i → UDP JPEG color/depth/raw
ENABLE_D1 = "true"       # d1 serve + bridge
ENABLE_PICK = "true"     # approche + séquence D1
# ---------------------------------------------------------------------------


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

    enable_camera = LaunchConfiguration("enable_camera")
    enable_d1 = LaunchConfiguration("enable_d1")
    enable_pick = LaunchConfiguration("enable_pick")
    iface = LaunchConfiguration("iface")

    return LaunchDescription([
        DeclareLaunchArgument("enable_camera", default_value=ENABLE_CAMERA),
        DeclareLaunchArgument("enable_d1", default_value=ENABLE_D1),
        DeclareLaunchArgument("enable_pick", default_value=ENABLE_PICK),
        DeclareLaunchArgument("iface", default_value="eth0"),

        SetEnvironmentVariable("LD_LIBRARY_PATH", _ros_library_path()),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", eth_xml),

        # ---- caméra ----
        Node(
            condition=IfCondition(enable_camera),
            package="go2_camera_bridge",
            executable="camera_bridge",
            name="go2_camera_bridge",
            output="screen",
            parameters=[{
                "pc_ip": "192.168.23.74",
                "udp_port": 5007,
                "depth_udp_port": 5008,
                "depth_raw_port": 5009,
                "enable_depth": True,
                "enable_raw_depth": True,
                "width": 640,
                "height": 480,
                "fps": 15,
                "jpeg_quality": 60,
                "depth_jpeg_quality": 50,
                "chunk_size": 1200,
                "intrinsics_period": 0.5,
            }],
        ),

        # ---- bras D1 ----
        Node(
            condition=IfCondition(enable_d1),
            package="d1_arm",
            executable="d1",
            arguments=["serve", "--iface", iface],
            output="screen",
        ),
        Node(
            condition=IfCondition(enable_d1),
            package="d1_arm",
            executable="d1_bridge.py",
            parameters=[{"port": 5591}],
            output="screen",
        ),

        # ---- approche + séquence ----
        Node(
            condition=IfCondition(enable_pick),
            package="go2_pick",
            executable="approach_pick",
            name="go2_approach_pick",
            output="screen",
            parameters=[{
                "udp_port": 5010,
                "status_host": "192.168.23.74",
                "status_udp_port": 5011,
                "odom_topic": "/utlidar/robot_odom",
                "reach_x": -0.075,
                "reach_y": -0.47,
                "max_goal_dist": 8.0,
                "side_first": 0.30,
                "pos_tol": 0.10,
                "goal_max_vx": 0.30,
                "goal_max_vy": 0.35,
                "min_vx": 0.18,
                "min_vy": 0.25,
                "near_max_vx": 0.22,
                "near_max_vy": 0.30,
                "sequence_script": "/home/unitree/pfe_ws/src/arm/d1_sequence_v2.py",
                "run_sequence": True,
                "auto_stand": True,
                "reset_arm_on_start": True,
            }],
        ),
    ])
