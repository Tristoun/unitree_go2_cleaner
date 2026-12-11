"""Go2 approach + D1 sequence (sport/odom on eth0 DDS)."""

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
            package="go2_pick",
            executable="approach_pick",
            name="go2_approach_pick",
            output="screen",
            parameters=[{
                "udp_port": 5010,
                "status_host": "10.42.0.199",
                "status_udp_port": 5011,
                "odom_topic": "/utlidar/robot_odom",
                # Objet à droite / un peu derrière — gros décalage Y.
                "reach_x": 0.09,
                "reach_y": -0.45,
                "reach_y_min": -0.35,
                "max_goal_dist": 8.0,
                "side_first": 0.30,
                "pos_tol": 0.05,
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
                "verify_enable": True,
                "verify_backoff_m": 1.5,
                "max_pick_attempts": 2,
                "side_check": True,
                "side_clearance": 0.75,
            }],
        ),
    ])
