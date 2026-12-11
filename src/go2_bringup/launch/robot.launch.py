"""Jetson — bringup Go2 (caméra + D1 + Hesai + obstacles + patrouille).

Active / coupe chaque bloc via les flags ENABLE_* en tête de fichier,
ou en CLI :

  ros2 launch go2_bringup robot.launch.py enable_patrol:=false
  ros2 launch go2_bringup robot.launch.py enable_lidar:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------------------
# Flags — True/False (string) : commente mentalement / bascule ici
# ---------------------------------------------------------------------------
ENABLE_CAMERA = "false"    # heavy JPEG/depth bridge — off when edge vision on
ENABLE_EDGE_VISION = "true"  # local YOLO imgsz=960 → UDP dets + light preview
ENABLE_D1 = "true"         # d1 serve + bridge
ENABLE_LIDAR = "true"      # Hesai PandarXT-16 → /lidar_points (eth0 192.168.123.x)
ENABLE_OBSTACLES = "true"  # clusters + front_blocked
ENABLE_PATROL = "true"     # path follower UDP :5006 → sport Move
ENABLE_PICK = "true"       # approach + d1_sequence (cohabite avec patrouille via /go2/pick_busy)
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
    enable_edge_vision = LaunchConfiguration("enable_edge_vision")
    enable_d1 = LaunchConfiguration("enable_d1")
    enable_lidar = LaunchConfiguration("enable_lidar")
    enable_obstacles = LaunchConfiguration("enable_obstacles")
    enable_patrol = LaunchConfiguration("enable_patrol")
    enable_pick = LaunchConfiguration("enable_pick")
    iface = LaunchConfiguration("iface")

    hesai_share = get_package_share_directory("hesai_ros_driver")
    hesai_config = os.path.join(hesai_share, "config", "config.yaml")
    model_pt = os.path.expanduser("~/pfe_ws/models/taco_yolov8s.pt")
    if not os.path.isfile(model_pt):
        model_pt = os.path.expanduser(
            "~/pfe_ws/src/unitree_d435i/models/taco_yolov8s.pt"
        )

    return LaunchDescription([
        DeclareLaunchArgument("enable_camera", default_value=ENABLE_CAMERA),
        DeclareLaunchArgument("enable_edge_vision", default_value=ENABLE_EDGE_VISION),
        DeclareLaunchArgument("enable_d1", default_value=ENABLE_D1),
        DeclareLaunchArgument("enable_lidar", default_value=ENABLE_LIDAR),
        DeclareLaunchArgument("enable_obstacles", default_value=ENABLE_OBSTACLES),
        DeclareLaunchArgument("enable_patrol", default_value=ENABLE_PATROL),
        DeclareLaunchArgument("enable_pick", default_value=ENABLE_PICK),
        DeclareLaunchArgument("iface", default_value="eth0"),

        SetEnvironmentVariable("LD_LIBRARY_PATH", _ros_library_path()),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        SetEnvironmentVariable("CYCLONEDDS_URI", eth_xml),

        # ---- caméra (legacy full JPEG/depth bridge) ----
        Node(
            condition=IfCondition(enable_camera),
            package="go2_camera_bridge",
            executable="camera_bridge",
            name="go2_camera_bridge",
            output="screen",
            parameters=[{
                "pc_ip": "10.42.0.199",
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

        # ---- edge vision: YOLO imgsz=960 local → dets UDP + light preview ----
        Node(
            condition=IfCondition(enable_edge_vision),
            package="go2_camera_bridge",
            executable="edge_vision",
            name="go2_edge_vision",
            output="screen",
            parameters=[{
                "pc_ip": "10.42.0.199",
                "udp_port": 5007,
                "dets_udp_port": 5016,
                "width": 640,
                "height": 480,
                "fps": 10,
                "model_path": model_pt,
                "engine_path": os.path.expanduser(
                    "~/pfe_ws/models/taco_yolov8s_fp16.engine"
                ),
                "imgsz": 960,
                "conf": 0.25,
                "preview_enable": True,
                "preview_width": 320,
                "preview_height": 240,
                "preview_quality": 40,
                "preview_stride": 2,
                "infer_stride": 1,
                "chunk_size": 1400,
                "intrinsics_period": 1.0,
                "min_depth": 0.25,
                "max_depth": 8.0,
                "depth_margin": 0.15,
                "frame_id": "camera_color_optical_frame",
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

        # ---- Hesai PandarXT-16 (pas de RViz sur le Jetson) ----
        # config.yaml: device 192.168.123.20 · host eth0 192.168.123.18 · /lidar_points
        Node(
            condition=IfCondition(enable_lidar),
            namespace="hesai_ros_driver",
            package="hesai_ros_driver",
            executable="hesai_ros_driver_node",
            name="hesai_xt16",
            output="screen",
            parameters=[{"config_path": hesai_config}],
        ),
        # TF lidar → base_link. Avant réel ≈ Hesai -Y → yaw +90° vers base +X.
        # Foxy CLI: x y z yaw pitch roll parent child
        Node(
            condition=IfCondition(enable_lidar),
            package="tf2_ros",
            executable="static_transform_publisher",
            name="hesai_xt16_tf",
            arguments=["0.10", "0.0", "0.22", "1.57079632679", "0", "0", "base_link", "hesai_xt16"],
        ),

        # ---- obstacles locaux + corridor avant (léger, DDS → Foxglove) ----
        Node(
            condition=IfCondition(enable_obstacles),
            package="go2_obstacles",
            executable="obstacle_node",
            name="go2_obstacles",
            output="screen",
            parameters=[{
                "cloud_topic": "/lidar_points",
                "frame_id": "base_link",
                "lidar_x": 0.10,
                "lidar_y": 0.0,
                "lidar_z": 0.22,
                "lidar_yaw": 1.57079632679,  # Hesai -Y → base +X (évite inversion avant/arrière)
                "z_min": 0.08,
                "z_max": 1.50,
                "range_min": 0.35,   # ignore armature Hesai
                "range_max": 30.0,  # voir loin (XT16)
                "body_radius": 0.55,  # ignore corps / boîte collée
                "x_min": 0.0,        # ignore arrière (bras D1)
                "front_x_min": 0.25,
                "front_x_max": 1.50,
                "front_y_half": 0.30,
                "block_clearance": 0.90,
                "grid_res": 0.25,
                "min_cell_points": 3,  # clusters lointains plus clairsemés
                "point_stride": 6,     # CPU: subsample cloud (was 3 → ~90% d'un core)
                "cloud_stride": 2,     # process 1 cloud / 2 (~5 Hz obst)
                "udp_max_obstacles": 200,
                # UDP → lidar_dog (host), pas de DDS Foxy↔Jazzy
                "pc_ip": "10.42.0.199",
                "udp_port": 5012,      # go2_perception / Foxglove
                "udp_port_ui": 5013,   # lidar_viewer Qt
            }],
        ),

        # ---- patrouille (UDP path :5006 → sport Move ; frein sur obstacles) ----
        Node(
            condition=IfCondition(enable_patrol),
            package="go2_patrol_control",
            executable="path_follower",
            name="go2_path_follower",
            output="screen",
            parameters=[{
                "path_udp_port": 5006,
                "gui_host": "10.42.0.199",
                "gui_udp_port": 5005,
                "cmd_vel_udp_port": 5014,
                "teleop_udp_port": 5015,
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
                "obstacle_stop": True,
                "obstacle_stop_x": 1.20,
                "obstacle_stop_y": 0.45,
                # Empreinte : boîte gauche jusqu’à 43 cm du centre
                "robot_half_left": 0.43,
                "robot_half_right": 0.20,
                "avoid_margin": 0.12,
                "obst_cell_half": 0.13,
                "avoid_after_sec": 10.0,
                "avoid_back_sec": 1.2,
                "avoid_side_sec": 1.8,
                "avoid_side_min_sec": 0.7,
                "avoid_side_max_sec": 4.5,
                "avoid_fwd_sec": 1.5,
                "avoid_max_attempts": 2,
                # Perte de lien PC (plus de heartbeat GUI) → StandDown + reset bras
                "pc_watchdog": True,
                "pc_watchdog_sec": 3.0,
                "pick_udp_port": 5010,
            }],
        ),

        # ---- approche + séquence pick (patrouille en hold via /go2/pick_busy) ----
        Node(
            condition=IfCondition(enable_pick),
            package="go2_pick",
            executable="approach_pick",
            name="go2_approach_pick",
            output="screen",
            parameters=[{
                "udp_port": 5010,
                "status_host": "10.42.0.199",
                "status_udp_port": 5011,
                "gui_udp_port": 5005,
                "cmd_vel_udp_port": 5014,
                "odom_topic": "/utlidar/robot_odom",
                "reach_x": 0.09,
                "reach_y": -0.45,
                "reach_y_min": -0.35,  # déjà assez à droite → pas de crab gauche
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
                "require_patrol": True,  # pick seulement si patrouille active
                # Patrouille gère le stand ; pick reset le bras au boot
                "auto_stand": False,
                "reset_arm_on_start": True,
                # Grab → raise panier → recul → vérif → deposit | HOME+retry (max 2)
                "verify_enable": True,
                "verify_backoff_m": 1.5,
                "max_pick_attempts": 2,
                "verify_timeout_sec": 12.0,
                # Place à côté de l'objet : obstacle latéral < 0.75 m → attend autre sens
                "side_check": True,
                "side_clearance": 0.75,
            }],
        ),
    ])
