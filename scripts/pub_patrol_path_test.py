#!/usr/bin/env python3
"""Publish one nav_msgs/Path on /go2/patrol_path for DDS smoke tests."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class Pub(Node):
    def __init__(self):
        super().__init__('patrol_path_dds_test_pub')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(Path, '/go2/patrol_path', qos)
        self.timer = self.create_timer(1.0, self.tick)
        self.n = 0

    def tick(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for i in range(5):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(i)
            ps.pose.position.y = 0.5 * math.sin(i)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub.publish(msg)
        self.n += 1
        self.get_logger().info(
            'published /go2/patrol_path (%d poses) #%d  domain=%s'
            % (len(msg.poses), self.n, self.get_namespace())
        )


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
