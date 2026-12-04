
#!/usr/bin/env python3

import json
import math
import socket

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class RobotUdpBridge(Node):
    def __init__(self):
        super().__init__('robot_udp_bridge')

        # Remplacer par l'adresse IPv4 du PC Linux.
        self.declare_parameter('pc_ip', '192.168.23.74')
        self.declare_parameter('udp_port', 5005)

        # Remplacer par les topics réellement présents sur le Go2.
        self.declare_parameter('scan_topic', '/utlidar/cloud')
        self.declare_parameter('odom_topic', '/utlidar/robot_odom')

        pc_ip = self.get_parameter('pc_ip').value
        udp_port = int(self.get_parameter('udp_port').value)
        scan_topic = self.get_parameter('scan_topic').value
        odom_topic = self.get_parameter('odom_topic').value

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.destination = (pc_ip, udp_port)

        self.last_odom = None

        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.on_scan, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self.on_odom, 10
        )

        self.get_logger().info(
            f'UDP vers {pc_ip}:{udp_port}; '
            f'scan={scan_topic}; odom={odom_topic}'
        )

    def send_json(self, obj):
        try:
            payload = json.dumps(
                obj, separators=(',', ':'), allow_nan=False
            ).encode('utf-8')
            self.sock.sendto(payload, self.destination)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f'Envoi UDP impossible: {exc}')

    def on_scan(self, msg):
        self.send_json({
            'type': 'scan',
            'angle_min': float(msg.angle_min),
            'angle_inc': float(msg.angle_increment),
            'range_min': float(msg.range_min),
            'range_max': float(msg.range_max),
            'ranges': [
                float(r) if math.isfinite(r) else 0.0
                for r in msg.ranges
            ],
        })

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    @staticmethod
    def wrap_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        current = (
            float(p.x),
            float(p.y),
            self.yaw_from_quaternion(q)
        )

        if self.last_odom is not None:
            old_x, old_y, old_yaw = self.last_odom
            x, y, yaw = current
            dx_w, dy_w = x - old_x, y - old_y
            dtheta = self.wrap_angle(yaw - old_yaw)
            # World delta → robot frame at previous pose (GUI Pose2D.integrate).
            c = math.cos(old_yaw)
            s = math.sin(old_yaw)
            self.send_json({
                'type': 'odom',
                'dx': c * dx_w + s * dy_w,
                'dy': -s * dx_w + c * dy_w,
                'dtheta': dtheta,
            })

        self.last_odom = current

    def destroy_node(self):
        self.sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotUdpBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
