#!/usr/bin/env python3
"""Publish patrol path as JSON in std_msgs/String — Jazzy↔Foxy safe."""
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String


class Pub(Node):
    def __init__(self):
        super().__init__('patrol_path_json_pub')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(String, '/go2/patrol_path_json', qos)
        self.create_timer(1.0, self.tick)
        self.n = 0

    def tick(self):
        self.n += 1
        poses = [
            {'x': float(i), 'y': 0.5 * math.sin(i), 'theta': 0.0}
            for i in range(5)
        ]
        payload = {
            'frame_id': 'map',
            'seq': self.n,
            'poses': poses,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.pub.publish(msg)
        self.get_logger().info('json path #%d (%d poses)' % (self.n, len(poses)))


def main():
    rclpy.init()
    node = Pub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
