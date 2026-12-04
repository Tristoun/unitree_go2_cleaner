#!/usr/bin/env python3
"""XT16 PointCloud2 -> LaserScan in hesai_lidar frame (TF does extrinsic)."""

import math
import time
import traceback

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, LaserScan
from nav_msgs.msg import Odometry


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        self.declare_parameter('cloud_topic', '/lidar_points')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/utlidar/robot_odom')
        self.declare_parameter('output_frame', 'base_link')
        # Sensor -> base translation (metres). Rotation via yaw_offset.
        self.declare_parameter('offset_x', 0.15)
        self.declare_parameter('offset_y', 0.0)
        self.declare_parameter('offset_z', 0.12)
        self.declare_parameter('yaw_offset', 0.0)
        # Height slice in base_link (metres above ground plane z=0)
        self.declare_parameter('min_height', 0.05)
        self.declare_parameter('max_height', 0.25)
        self.declare_parameter('range_min', 0.55)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('angle_increment', 0.01)
        self.declare_parameter('point_stride', 6)
        self.declare_parameter('min_period', 0.15)
        # Skip scans while turning hard (reduces pose smear / double walls)
        self.declare_parameter('max_yaw_rate', 0.8)

        cloud_topic = self.get_parameter('cloud_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        self.output_frame = self.get_parameter('output_frame').value
        self.ox = float(self.get_parameter('offset_x').value)
        self.oy = float(self.get_parameter('offset_y').value)
        self.oz = float(self.get_parameter('offset_z').value)
        self.yaw_off = float(self.get_parameter('yaw_offset').value)
        self._c_yaw = math.cos(self.yaw_off)
        self._s_yaw = math.sin(self.yaw_off)
        self.min_h = float(self.get_parameter('min_height').value)
        self.max_h = float(self.get_parameter('max_height').value)
        self.r_min = float(self.get_parameter('range_min').value)
        self.r_max = float(self.get_parameter('range_max').value)
        self.inc = float(self.get_parameter('angle_increment').value)
        self.stride = max(1, int(self.get_parameter('point_stride').value))
        self.min_period = float(self.get_parameter('min_period').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        self.n = int(round(2.0 * np.pi / self.inc))

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        cloud_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        cloud_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub = self.create_publisher(LaserScan, scan_topic, scan_qos)
        self.create_subscription(PointCloud2, cloud_topic, self.cb, cloud_be)
        self.create_subscription(PointCloud2, cloud_topic, self.cb, cloud_rel)
        self.create_subscription(Odometry, odom_topic, self._odom_cb, odom_qos)

        self._last_t = 0.0
        self._last_ns = -1
        self._yaw_rate = 0.0
        self.n_in = 0
        self.n_out = 0
        self.n_skip = 0
        self.n_turn = 0
        self.n_err = 0
        self.last = {}
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f'{cloud_topic} -> {scan_topic} frame={self.output_frame} '
            f'({self.n} rays, max_yaw_rate={self.max_yaw_rate})'
        )

    def _odom_cb(self, msg: Odometry):
        self._yaw_rate = float(msg.twist.twist.angular.z)

    def cb(self, m: PointCloud2):
        ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        if ns == self._last_ns:
            return
        now = time.monotonic()
        if (now - self._last_t) < self.min_period:
            self.n_skip += 1
            return
        if abs(self._yaw_rate) > self.max_yaw_rate:
            self.n_turn += 1
            return
        self._last_ns = ns
        self._last_t = now
        try:
            self.n_in += 1
            self._process(m)
            self.n_out += 1
        except Exception:
            self.n_err += 1
            self.get_logger().error(traceback.format_exc())

    def _process(self, m: PointCloud2):
        fields = {f.name: f.offset for f in m.fields}
        n = m.width * m.height
        step = m.point_step
        if n <= 0 or n * step != len(m.data):
            raise ValueError(f'bad cloud n={n} step={step} data={len(m.data)}')

        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, step)[::self.stride]
        x = raw[:, fields['x']:fields['x'] + 4].copy().view(np.float32).ravel()
        y = raw[:, fields['y']:fields['y'] + 4].copy().view(np.float32).ravel()
        z = raw[:, fields['z']:fields['z'] + 4].copy().view(np.float32).ravel()

        good = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        x, y, z = x[good], y[good], z[good]
        # Optional yaw mount offset, then translate into base_link
        if abs(self.yaw_off) > 1e-6:
            xr = self._c_yaw * x - self._s_yaw * y
            yr = self._s_yaw * x + self._c_yaw * y
            x, y = xr, yr
        x = x + self.ox
        y = y + self.oy
        z = z + self.oz
        r = np.hypot(x, y)
        ok = (z > self.min_h) & (z < self.max_h) & (r > self.r_min) & (r < self.r_max)

        ranges = np.full(self.n, np.inf, dtype=np.float32)
        if np.any(ok):
            ang = np.arctan2(y[ok], x[ok])
            idx = ((ang + np.pi) / self.inc).astype(np.int32) % self.n
            np.minimum.at(ranges, idx, r[ok].astype(np.float32))

        s = LaserScan()
        # Hesai stamps are often seconds behind ROS time → TF lookup fails /
        # pose jumps. Stamp with now so scan matches current odom TF.
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = self.output_frame
        s.angle_min = -np.pi
        s.angle_increment = self.inc
        s.angle_max = s.angle_min + self.inc * (self.n - 1)
        s.scan_time = float(self.min_period)
        s.range_min = self.r_min
        s.range_max = self.r_max
        s.ranges = ranges.tolist()
        self.pub.publish(s)
        self.last = {
            'pts': int(good.sum()),
            'slice': int(ok.sum()),
            'hits': int(np.isfinite(ranges).sum()),
            'wz': round(self._yaw_rate, 2),
        }

    def report(self):
        line = (f'in={self.n_in} out={self.n_out} skip={self.n_skip} '
                f'turn={self.n_turn} err={self.n_err} {self.last}')
        try:
            with open('/tmp/cloud_to_scan_status.txt', 'w') as f:
                f.write(line + '\n')
        except Exception:
            pass
        self.get_logger().info(line)


def main(args=None):
    rclpy.init(args=args)
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
