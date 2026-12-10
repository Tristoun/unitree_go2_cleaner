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

import numpy as np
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


def _xyz_numpy(msg: PointCloud2, stride_pts: int) -> np.ndarray:
    """Return (N,3) float32 XYZ subsampled by stride. Empty if unsupported layout."""
    fmap = {f.name: f for f in msg.fields}
    for name in ("x", "y", "z"):
        if name not in fmap or fmap[name].datatype != PointField.FLOAT32:
            return np.zeros((0, 3), dtype=np.float32)
    off_x = fmap["x"].offset
    off_y = fmap["y"].offset
    off_z = fmap["z"].offset
    point_step = int(msg.point_step)
    n = int(msg.width) * int(msg.height)
    if n <= 0 or point_step <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    usable = (len(raw) // point_step) * point_step
    if usable <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    pts = raw[:usable].reshape(-1, point_step)
    if pts.shape[0] > n:
        pts = pts[:n]
    stride = max(1, int(stride_pts))
    pts = pts[::stride]
    if off_x == 0 and off_y == 4 and off_z == 8:
        xyz = pts[:, :12].view(np.float32).reshape(-1, 3).copy()
    else:
        xyz = np.empty((pts.shape[0], 3), dtype=np.float32)
        xyz[:, 0] = pts[:, off_x : off_x + 4].view(np.float32).reshape(-1)
        xyz[:, 1] = pts[:, off_y : off_y + 4].view(np.float32).reshape(-1)
        xyz[:, 2] = pts[:, off_z : off_z + 4].view(np.float32).reshape(-1)
    return xyz


class ObstacleNode(Node):
    def __init__(self):
        super().__init__("go2_obstacles")
        p = self.declare_parameter

        self.cloud_topic = str(p("cloud_topic", "/lidar_points").value)
        self.frame_out = str(p("frame_id", "base_link").value)
        self.lx = float(p("lidar_x", 0.10).value)
        self.ly = float(p("lidar_y", 0.0).value)
        self.lz = float(p("lidar_z", 0.22).value)
        self.lyaw = float(p("lidar_yaw", 1.57079632679).value)

        self.z_min = float(p("z_min", 0.08).value)
        self.z_max = float(p("z_max", 1.50).value)
        self.range_min = float(p("range_min", 0.35).value)
        self.range_max = float(p("range_max", 30.0).value)
        self.body_radius = float(p("body_radius", 0.55).value)
        self.x_min = float(p("x_min", 0.0).value)
        self.stride = int(p("point_stride", 6).value)
        self.cloud_stride = max(1, int(p("cloud_stride", 2).value))
        self.grid = float(p("grid_res", 0.25).value)
        self.min_pts = int(p("min_cell_points", 3).value)

        self.front_x0 = float(p("front_x_min", 0.25).value)
        self.front_x1 = float(p("front_x_max", 1.50).value)
        self.front_y = float(p("front_y_half", 0.30).value)
        self.block_dist = float(p("block_clearance", 0.90).value)

        self.pc_ip = str(p("pc_ip", "10.31.59.183").value)
        self.udp_port = int(p("udp_port", 5012).value)
        self.udp_port_ui = int(p("udp_port_ui", 5013).value)
        self.udp_max = int(p("udp_max_obstacles", 200).value)
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cloud_i = 0
        self._c = math.cos(self.lyaw)
        self._s = math.sin(self.lyaw)

        # Match Hesai driver (RELIABLE). BEST_EFFORT often gets zero msgs with Cyclone.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, qos)

        self.pub_poses = self.create_publisher(PoseArray, "/go2/obstacles", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/go2/obstacle_markers", 10)
        self.pub_blocked = self.create_publisher(Bool, "/go2/front_blocked", 10)
        self.pub_clear = self.create_publisher(Float32, "/go2/front_clearance", 10)

        self.get_logger().info(
            "obstacles · cloud=%s stride=%d cloud_stride=%d → UDP %s:%d+%d"
            % (
                self.cloud_topic,
                self.stride,
                self.cloud_stride,
                self.pc_ip,
                self.udp_port,
                self.udp_port_ui,
            )
        )

    def on_cloud(self, msg: PointCloud2):
        self._cloud_i += 1
        if (self._cloud_i % self.cloud_stride) != 0:
            return

        stamp = msg.header.stamp
        xyz = _xyz_numpy(msg, self.stride)
        if xyz.size == 0:
            return

        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        x, y, z = x[finite], y[finite], z[finite]
        if x.size == 0:
            return

        r_lidar = np.sqrt(x * x + y * y + z * z)
        m = (r_lidar >= self.range_min) & (r_lidar <= self.range_max)
        x, y, z = x[m], y[m], z[m]
        if x.size == 0:
            return

        bx = self._c * x - self._s * y + self.lx
        by = self._s * x + self._c * y + self.ly
        bz = z + self.lz

        m = (
            (bz >= self.z_min)
            & (bz <= self.z_max)
            & (bx >= self.x_min)
        )
        bx, by, bz = bx[m], by[m], bz[m]
        if bx.size == 0:
            front_min = None
            obstacles = []
        else:
            r = np.hypot(bx, by)
            m = (r >= self.body_radius) & (r <= self.range_max)
            bx, by, bz = bx[m], by[m], bz[m]

            front_min = None
            if bx.size:
                fm = (
                    (bx >= self.front_x0)
                    & (bx <= self.front_x1)
                    & (np.abs(by) <= self.front_y)
                )
                if np.any(fm):
                    front_min = float(np.min(bx[fm]))

            obstacles = []
            if bx.size:
                gx = np.floor(bx / self.grid).astype(np.int32)
                gy = np.floor(by / self.grid).astype(np.int32)
                # pack cell key
                key = (gx.astype(np.int64) << 32) ^ (
                    gy.astype(np.int64) & np.int64(0xFFFFFFFF)
                )
                order = np.argsort(key)
                key_s = key[order]
                bx_s, by_s, bz_s = bx[order], by[order], bz[order]
                uniq, start, counts = np.unique(
                    key_s, return_index=True, return_counts=True
                )
                for i, cnt in enumerate(counts):
                    if int(cnt) < self.min_pts:
                        continue
                    s = int(start[i])
                    e = s + int(cnt)
                    obstacles.append(
                        (
                            float(bx_s[s:e].mean()),
                            float(by_s[s:e].mean()),
                            float(bz_s[s:e].mean()),
                            int(cnt),
                        )
                    )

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

        marr = MarkerArray()
        clear = Marker()
        clear.header = pa.header
        clear.ns = "go2_obstacles"
        clear.id = 0
        clear.action = Marker.DELETEALL
        marr.markers.append(clear)
        for i, (cx, cy, cz, npts) in enumerate(obstacles):
            mkr = Marker()
            mkr.header = pa.header
            mkr.ns = "go2_obstacles"
            mkr.id = i + 1
            mkr.type = Marker.CYLINDER
            mkr.action = Marker.ADD
            mkr.pose.position.x = float(cx)
            mkr.pose.position.y = float(cy)
            mkr.pose.position.z = float(max(0.05, cz))
            mkr.pose.orientation.w = 1.0
            mkr.scale.x = self.grid
            mkr.scale.y = self.grid
            mkr.scale.z = 0.25
            mkr.color.r, mkr.color.g, mkr.color.b, mkr.color.a = 1.0, 0.45, 0.05, 0.85
            mkr.lifetime.sec = 0
            mkr.lifetime.nanosec = 400000000
            marr.markers.append(mkr)
        self.pub_markers.publish(marr)

        clearance = float(front_min) if front_min is not None else float(self.front_x1)
        blocked = front_min is not None and front_min <= self.block_dist
        self.pub_blocked.publish(Bool(data=bool(blocked)))
        self.pub_clear.publish(Float32(data=clearance))
        self._send_udp(stamp, obstacles, blocked, clearance)

    def _send_udp(self, stamp, obstacles, blocked, clearance):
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
