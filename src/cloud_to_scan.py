#!/usr/bin/env python3
import time
import traceback
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, LaserScan

CLOUD_TOPIC = '/lidar_points'
OFFSET = (0.15, 0.0, 0.12)      # base_link -> hesai_lidar (sans rotation)
MIN_H, MAX_H = -0.1, 0.4        # hauteur relative à base_link
R_MIN, R_MAX = 0.3, 15.0
INC = 0.0058


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(PointCloud2, CLOUD_TOPIC,
                                 self.cb, qos_profile_sensor_data)
        self.n = int(round(2 * np.pi / INC))

        self.n_in = 0
        self.n_out = 0
        self.n_err = 0
        self.last = {}
        self.t_start = time.time()
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f'Demarre: abonne a {CLOUD_TOPIC}, publie /scan ({self.n} rayons)')

    def cb(self, m):
        try:
            self.n_in += 1
            if self.n_in == 1:
                self.get_logger().info(
                    f'1er nuage recu: frame={m.header.frame_id} '
                    f'w={m.width} h={m.height} point_step={m.point_step} '
                    f'len(data)={len(m.data)} '
                    f'fields={[(f.name, f.offset, f.datatype) for f in m.fields]}')

            f = {fl.name: fl.offset for fl in m.fields}
            n = m.width * m.height
            if n * m.point_step != len(m.data):
                raise ValueError(
                    f'taille incoherente: {n}*{m.point_step} != {len(m.data)}')

            buf = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
            x = buf[:, f['x']:f['x'] + 4].copy().view(np.float32).ravel()
            y = buf[:, f['y']:f['y'] + 4].copy().view(np.float32).ravel()
            z = buf[:, f['z']:f['z'] + 4].copy().view(np.float32).ravel()
            good = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            x, y, z = x[good], y[good], z[good]

            x = x + OFFSET[0]
            y = y + OFFSET[1]
            z = z + OFFSET[2]
            r = np.hypot(x, y)
            ok = (z > MIN_H) & (z < MAX_H) & (r > R_MIN) & (r < R_MAX)

            ranges = np.full(self.n, np.inf, dtype=np.float32)
            if ok.any():
                ang = np.arctan2(y[ok], x[ok])
                idx = ((ang + np.pi) / INC).astype(int) % self.n
                np.minimum.at(ranges, idx, r[ok].astype(np.float32))

            s = LaserScan()
            s.header.stamp = m.header.stamp
            s.header.frame_id = 'base_link'
            s.angle_min = -float(np.pi)
            s.angle_increment = INC
            s.angle_max = s.angle_min + INC * (self.n - 1)
            s.scan_time = 0.1
            s.range_min = R_MIN
            s.range_max = R_MAX
            s.ranges = ranges.tolist()
            self.pub.publish(s)
            self.n_out += 1

            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.last = {
                'pts_total': n,
                'pts_finis': int(good.sum()),
                'pts_dans_tranche': int(ok.sum()),
                'rayons_finis': int(np.isfinite(ranges).sum()),
                'age_stamp_s': round(time.time() - stamp, 3),
            }
        except Exception:
            self.n_err += 1
            self.get_logger().error('Exception dans cb:\n' + traceback.format_exc())

    def report(self):
        up = time.time() - self.t_start
        if self.n_in == 0:
            pubs = self.count_publishers(CLOUD_TOPIC)
            clouds = [t for t, types in self.get_topic_names_and_types()
                      if 'sensor_msgs/msg/PointCloud2' in types]
            self.get_logger().warn(
                f'[{up:.0f}s] AUCUN nuage recu sur {CLOUD_TOPIC} '
                f'(publishers visibles: {pubs}). '
                f'Topics PointCloud2 vus: {clouds}')
            return
        self.get_logger().info(
            f'in={self.n_in} out={self.n_out} err={self.n_err} {self.last}')


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()