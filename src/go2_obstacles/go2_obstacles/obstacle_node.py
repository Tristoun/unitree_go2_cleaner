#!/usr/bin/env python3
"""Hesai /lidar_points → obstacles 2D + front corridor (Jetson-local).

Étape 1 : clusters XY (hauteur filtrée) → /go2/obstacles + markers
Étape 2 : corridor avant → /go2/front_blocked + /go2/front_clearance

Publie aussi en UDP JSON vers le PC (Jazzy/Foxy incompatibles en DDS typé) :
  pc_ip:udp_port  magic type=obstacles  (défaut :5012)

Les points sont ramenés en base_link via extrinsics static (params).
"""
from __future__ import annotations

import json
import math
import socket
import struct
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Header
from visualization_msgs.msg import Marker, MarkerArray


def _field_map(msg: PointCloud2):
    return {f.name: f for f in msg.fields}


def _unpack_xyz(msg: PointCloud2, stride_pts: int = 4):
    """Yield (x,y,z) every stride_pts points. Supports float32 xyz."""
    fmap = _field_map(msg)
    for name in ("x", "y", "z"):
        if name not in fmap or fmap[name].datatype != PointField.FLOAT32:
            return
    off_x = fmap["x"].offset
    off_y = fmap["y"].offset
    off_z = fmap["z"].offset
    point_step = msg.point_step
    data = msg.data
    n = msg.width * msg.height
    # endianness
    fmt = "<fff" if not msg.is_bigendian else ">fff"
    # If x,y,z are contiguous at start (common), one unpack; else 3 reads.
    contiguous = off_x == 0 and off_y == 4 and off_z == 8
    i = 0
    while i < n:
        base = i * point_step
        if base + point_step > len(data):
            break
        if contiguous:
            x, y, z = struct.unpack_from(fmt, data, base)
        else:
            x = struct.unpack_from("<f" if not msg.is_bigendian else ">f", data, base + off_x)[0]
            y = struct.unpack_from("<f" if not msg.is_bigendian else ">f", data, base + off_y)[0]
            z = struct.unpack_from("<f" if not msg.is_bigendian else ">f", data, base + off_z)[0]
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            yield (x, y, z)
        i += max(1, stride_pts)


def _yaw_rot(x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * x - s * y, s * x + c * y, z)


class ObstacleNode(Node):
    def __init__(self):
        super().__init__("go2_obstacles")
        p = self.declare_parameter

        self.cloud_topic = str(p("cloud_topic", "/lidar_points").value)
        self.frame_out = str(p("frame_id", "base_link").value)
        # Extrinsics lidar → base_link (approx Go2 top mount — à calibrer étape 6)
        self.lx = float(p("lidar_x", 0.10).value)
        self.ly = float(p("lidar_y", 0.0).value)
        self.lz = float(p("lidar_z", 0.22).value)
        # Hesai optical forward ≈ -Y capteur → base_link +X (avant)
        self.lyaw = float(p("lidar_yaw", 1.57079632679).value)

        self.z_min = float(p("z_min", 0.08).value)
        self.z_max = float(p("z_max", 1.50).value)
        # Ignore cage / armature autour du Hesai (frame lidar, mètres)
        self.range_min = float(p("range_min", 0.35).value)
        # XT16 ~30–40 m utiles — pas de coupe courte volontaire
        self.range_max = float(p("range_max", 30.0).value)
        # Corps + boîte / payload collés au chien (base_link XY)
        self.body_radius = float(p("body_radius", 0.55).value)
        # Demi-plan avant seulement : bras D1 + cage derrière polluent le lidar
        self.x_min = float(p("x_min", 0.0).value)
        self.stride = int(p("point_stride", 3).value)
        self.grid = float(p("grid_res", 0.25).value)
        # Loin = peu de points/cellule : seuil bas (sinon murs lointains disparaissent)
        self.min_pts = int(p("min_cell_points", 3).value)

        # Corridor avant (base_link)
        self.front_x0 = float(p("front_x_min", 0.25).value)
        self.front_x1 = float(p("front_x_max", 1.50).value)
        self.front_y = float(p("front_y_half", 0.30).value)
        self.block_dist = float(p("block_clearance", 0.90).value)

        # UDP → host PC (pas de DDS cross-distro)
        # :5012 = go2_perception / Foxglove · :5013 = lidar_viewer Qt
        self.pc_ip = str(p("pc_ip", "192.168.23.74").value)
        self.udp_port = int(p("udp_port", 5012).value)
        self.udp_port_ui = int(p("udp_port_ui", 5013).value)
        self.udp_max = int(p("udp_max_obstacles", 200).value)
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, qos)

        self.pub_poses = self.create_publisher(PoseArray, "/go2/obstacles", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/go2/obstacle_markers", 10)
        self.pub_blocked = self.create_publisher(Bool, "/go2/front_blocked", 10)
        self.pub_clear = self.create_publisher(Float32, "/go2/front_clearance", 10)

        self.get_logger().info(
            "obstacles · cloud=%s → base_link extrinsics (%.2f,%.2f,%.2f) yaw=%.2f · "
            "body_r=%.2f x_min=%.2f · front[%.2f..%.2f] ±y=%.2f block<%.2f · UDP %s:%d+%d"
            % (
                self.cloud_topic,
                self.lx,
                self.ly,
                self.lz,
                self.lyaw,
                self.body_radius,
                self.x_min,
                self.front_x0,
                self.front_x1,
                self.front_y,
                self.block_dist,
                self.pc_ip,
                self.udp_port,
                self.udp_port_ui,
            )
        )

    def to_base(self, x, y, z):
        xr, yr, zr = _yaw_rot(x, y, z, self.lyaw)
        return (xr + self.lx, yr + self.ly, zr + self.lz)

    def on_cloud(self, msg: PointCloud2):
        stamp = msg.header.stamp
        cells = defaultdict(list)
        front_min = None

        for x, y, z in _unpack_xyz(msg, self.stride):
            # Distance au capteur (avant extrinsics) → coupe l'armature
            r_lidar = math.sqrt(x * x + y * y + z * z)
            if r_lidar < self.range_min or r_lidar > self.range_max:
                continue
            bx, by, bz = self.to_base(x, y, z)
            if bz < self.z_min or bz > self.z_max:
                continue
            if bx < self.x_min:
                continue
            r = math.hypot(bx, by)
            if r < self.body_radius or r > self.range_max:
                continue

            # Front corridor clearance (étape 2)
            if (
                self.front_x0 <= bx <= self.front_x1
                and abs(by) <= self.front_y
            ):
                if front_min is None or bx < front_min:
                    front_min = bx

            gx = int(math.floor(bx / self.grid))
            gy = int(math.floor(by / self.grid))
            cells[(gx, gy)].append((bx, by, bz))

        obstacles = []
        for pts in cells.values():
            if len(pts) < self.min_pts:
                continue
            n = float(len(pts))
            cx = sum(p[0] for p in pts) / n
            cy = sum(p[1] for p in pts) / n
            cz = sum(p[2] for p in pts) / n
            obstacles.append((cx, cy, cz, len(pts)))

        # Publish poses
        pa = PoseArray()
        pa.header = Header(stamp=stamp, frame_id=self.frame_out)
        for cx, cy, cz, _n in obstacles:
            pose = Pose()
            pose.position.x = float(cx)
            pose.position.y = float(cy)
            pose.position.z = float(cz)
            pose.orientation.w = 1.0
            pa.poses.append(pose)
        self.pub_poses.publish(pa)

        # Markers obstacles (Foxglove)
        marr = MarkerArray()
        clear = Marker()
        clear.header = pa.header
        clear.ns = "go2_obstacles"
        clear.id = 0
        clear.action = Marker.DELETEALL
        marr.markers.append(clear)
        for i, (cx, cy, cz, npts) in enumerate(obstacles):
            m = Marker()
            m.header = pa.header
            m.ns = "go2_obstacles"
            m.id = i + 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(cx)
            m.pose.position.y = float(cy)
            m.pose.position.z = float(max(0.05, cz))
            m.pose.orientation.w = 1.0
            m.scale.x = self.grid
            m.scale.y = self.grid
            m.scale.z = 0.25
            # orange
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.45, 0.05, 0.85
            m.lifetime.sec = 0
            m.lifetime.nanosec = 400000000
            marr.markers.append(m)
        self.pub_markers.publish(marr)

        # Front blocked / clearance
        clearance = float(front_min) if front_min is not None else float(self.front_x1)
        blocked = front_min is not None and front_min <= self.block_dist
        self.pub_blocked.publish(Bool(data=bool(blocked)))
        self.pub_clear.publish(Float32(data=clearance))
        self._send_udp(stamp, obstacles, blocked, clearance)

    def _send_udp(self, stamp, obstacles, blocked, clearance):
        # Closest-first, capped for MTU-friendly datagrams
        ordered = sorted(obstacles, key=lambda o: math.hypot(o[0], o[1]))
        if len(ordered) > self.udp_max:
            ordered = ordered[: self.udp_max]
        payload = {
            "type": "obstacles",
            "frame_id": self.frame_out,
            "stamp_sec": int(stamp.sec),
            "stamp_nanosec": int(stamp.nanosec),
            "front_blocked": bool(blocked),
            "front_clearance": float(clearance),
            "front_x_min": self.front_x0,
            "front_x_max": self.front_x1,
            "front_y_half": self.front_y,
            "z_min": self.z_min,
            "z_max": self.z_max,
            "grid_res": self.grid,
            "block_clearance": self.block_dist,
            "obstacles": [
                {"x": float(cx), "y": float(cy), "z": float(cz), "n": int(n)}
                for cx, cy, cz, n in ordered
            ],
        }
        try:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._udp.sendto(data, (self.pc_ip, self.udp_port))
            if self.udp_port_ui and self.udp_port_ui != self.udp_port:
                self._udp.sendto(data, (self.pc_ip, self.udp_port_ui))
        except OSError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._udp.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
