#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path


class Sub(Node):
    def __init__(self):
        super().__init__('patrol_path_dds_test_sub')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(Path, '/go2/patrol_path', self.cb, qos)
        self.get_logger().info('waiting for /go2/patrol_path ...')

    def cb(self, msg):
        self.get_logger().info(
            'GOT Path frame=%s poses=%d first=(%.2f,%.2f)'
            % (
                msg.header.frame_id,
                len(msg.poses),
                msg.poses[0].pose.position.x if msg.poses else -1,
                msg.poses[0].pose.position.y if msg.poses else -1,
            )
        )


def main():
    rclpy.init()
    node = Sub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
