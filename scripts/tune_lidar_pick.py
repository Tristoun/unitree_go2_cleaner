#!/usr/bin/env python3
"""One-shot lidar pick tune : dump clusters côté droit / prior.

Usage (Jetson, bringup ou utlidar) :
  python3 ~/pfe_ws/scripts/tune_lidar_pick.py
  python3 ~/pfe_ws/scripts/tune_lidar_pick.py --prior-x 0.40 --prior-y -0.40
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, "/home/unitree/pfe_ws/src")
sys.path.insert(0, "/home/unitree/pfe_ws/install/go2_obstacles/lib/python3.8/site-packages")

from go2_obstacles.pick_cluster import (  # noqa: E402
    cluster_xy,
    detect_pick_object,
    filter_roi,
    ground_remove,
    j0_from_base_xy,
)
from go2_obstacles.obstacle_node import _unpack_xyz, _yaw_rot  # noqa: E402

LIDAR_X, LIDAR_Y, LIDAR_Z = 0.10, 0.0, 0.22
LIDAR_YAW = 1.57079632679
RANGE_MIN = 0.30


def to_base_hesai(x, y, z):
    xr, yr, zr = _yaw_rot(x, y, z, LIDAR_YAW)
    return (xr + LIDAR_X, yr + LIDAR_Y, zr + LIDAR_Z)


class Tune(Node):
    def __init__(self, topic, already_base):
        super().__init__("tune_lidar_pick")
        self.topic = topic
        self.already_base = already_base
        self.cloud = None
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(PointCloud2, topic, self._cb, qos)

    def _cb(self, msg):
        self.cloud = msg


def cloud_to_base(msg, already_base):
    pts = []
    for x, y, z in _unpack_xyz(msg, stride_pts=1):
        r = math.sqrt(x * x + y * y + z * z)
        if not math.isfinite(r) or r < RANGE_MIN or r > 6.0:
            continue
        if already_base:
            pts.append((x, y, z))
        else:
            pts.append(to_base_hesai(x, y, z))
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="")
    ap.add_argument("--prior-x", type=float, default=0.40)
    ap.add_argument("--prior-y", type=float, default=-0.40)
    ap.add_argument("--timeout", type=float, default=5.0)
    args = ap.parse_args()

    rclpy.init()
    # Auto topic
    topic = args.topic
    already_base = False
    if not topic:
        # prefer Hesai bringup, else Unitree base cloud
        topic = "/lidar_points"
    node = Tune(topic, already_base)
    t0 = time.time()
    while rclpy.ok() and node.cloud is None and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.cloud is None and topic == "/lidar_points":
        print("pas de /lidar_points — fallback /utlidar/cloud_base")
        node.destroy_node()
        topic = "/utlidar/cloud_base"
        already_base = True
        node = Tune(topic, already_base)
        t0 = time.time()
        while rclpy.ok() and node.cloud is None and time.time() - t0 < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)

    if node.cloud is None:
        print("FAIL: aucun cloud sur", topic)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    pts = cloud_to_base(node.cloud, already_base)
    print("cloud=%s  points_base=%d  prior=(%.2f, %.2f)" % (topic, len(pts), args.prior_x, args.prior_y))

    # Stats ROI droite
    right = [p for p in pts if 0.12 < p[0] < 1.2 and -0.95 < p[1] < -0.05]
    print("ROI droite points=%d" % len(right))
    if right:
        zs = sorted(p[2] for p in right)
        print(
            "  z: min=%.3f p20=%.3f med=%.3f max=%.3f"
            % (zs[0], zs[len(zs) // 5], zs[len(zs) // 2], zs[-1])
        )

    prior = (args.prior_x, args.prior_y)
    configs = [
        ("default", dict(prior_xy=prior, prior_radius=0.55)),
        ("loose_r0.75", dict(prior_xy=prior, prior_radius=0.75, min_pts=3, grid=0.06, ground_margin=0.04, min_height_above_ground=0.03)),
        ("loose_r0.90", dict(prior_xy=prior, prior_radius=0.90, min_pts=3, grid=0.05, ground_margin=0.035, min_height_above_ground=0.025, ground_pct=25)),
        ("no_prior_right", dict(prior_xy=None, prefer_y=-0.40, y_min=-1.0, y_max=-0.05, min_pts=3, grid=0.06)),
        ("bag_soft", dict(prior_xy=prior, prior_radius=0.80, min_pts=2, grid=0.05, ground_margin=0.03, min_height_above_ground=0.02, ground_pct=30, z_max=0.80)),
    ]

    for name, kw in configs:
        hit = detect_pick_object(pts, **kw)
        if hit is None:
            print("[%s] → NONE" % name)
            continue
        j0 = j0_from_base_xy(hit[0], hit[1])
        d = math.hypot(hit[0] - prior[0], hit[1] - prior[1])
        print(
            "[%s] → (%.2f, %.2f, %.2f) n=%d  J0=%.1f  d_prior=%.2f"
            % (name, hit[0], hit[1], hit[2], hit[3], j0, d)
        )

    # Top raw clusters near prior (debug)
    roi = filter_roi(
        pts,
        x_min=max(0.08, prior[0] - 0.9),
        x_max=prior[0] + 0.9,
        y_min=prior[1] - 0.9,
        y_max=prior[1] + 0.9,
        body_radius=0.25,
    )
    above, zg = ground_remove(roi, ground_pct=25, ground_margin=0.03, z_max=0.80)
    clusters = cluster_xy(above, grid=0.05, min_pts=2)
    clusters = sorted(
        clusters,
        key=lambda c: math.hypot(c[0] - prior[0], c[1] - prior[1]),
    )
    print("top clusters near prior (zg=%.3f, above=%d):" % (zg, len(above)))
    for c in clusters[:12]:
        d = math.hypot(c[0] - prior[0], c[1] - prior[1])
        print(
            "  (%.2f, %.2f, %.2f) n=%3d  d=%.2f  J0=%.1f"
            % (c[0], c[1], c[2], c[3], d, j0_from_base_xy(c[0], c[1]))
        )

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
