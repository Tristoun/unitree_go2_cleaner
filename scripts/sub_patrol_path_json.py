#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String


class Sub(Node):
    def __init__(self):
        super().__init__('patrol_path_json_sub')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/go2/patrol_path_json', self.cb, qos)
        self.get_logger().info('waiting /go2/patrol_path_json')

    def cb(self, msg):
        data = json.loads(msg.data)
        poses = data.get('poses') or []
        self.get_logger().info(
            'GOT seq=%s frame=%s poses=%d first=%s'
            % (data.get('seq'), data.get('frame_id'), len(poses),
               poses[0] if poses else None)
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
