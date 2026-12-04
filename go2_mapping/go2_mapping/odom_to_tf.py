#!/usr/bin/env python3
"""Broadcast odom -> base_link from Unitree /utlidar/robot_odom (2D-flat)."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q: Quaternion) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class OdomToTf(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.declare_parameter('odom_topic', '/utlidar/robot_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_odom_topic', '/odom')
        self.declare_parameter('stamp_with_now', True)
        # Critical for quadruped SLAM: drop pitch/roll/z so scans stay planar
        self.declare_parameter('flatten_to_2d', True)

        odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        out_topic = self.get_parameter('publish_odom_topic').value
        self.stamp_with_now = bool(self.get_parameter('stamp_with_now').value)
        self.flatten = bool(self.get_parameter('flatten_to_2d').value)

        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._tfb = TransformBroadcaster(self)
        self._odom_pub = self.create_publisher(Odometry, out_topic, qos_rel)
        self.create_subscription(Odometry, odom_topic, self._cb, qos_rel)
        self.get_logger().info(
            f'{odom_topic} -> TF {self.odom_frame}->{self.base_frame} '
            f'(flatten_2d={self.flatten})'
        )

    def _cb(self, msg: Odometry):
        stamp = self.get_clock().now().to_msg() if self.stamp_with_now else msg.header.stamp

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = 0.0 if self.flatten else msg.pose.pose.position.z
        if self.flatten:
            yaw = yaw_from_quat(msg.pose.pose.orientation)
            orient = quat_from_yaw(yaw)
        else:
            orient = msg.pose.pose.orientation

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame or msg.header.frame_id
        t.child_frame_id = self.base_frame or msg.child_frame_id
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation = orient
        self._tfb.sendTransform(t)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = t.header.frame_id
        out.child_frame_id = t.child_frame_id
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.position.z = z
        out.pose.pose.orientation = orient
        # Keep planar twist only
        out.twist.twist.linear.x = msg.twist.twist.linear.x
        out.twist.twist.linear.y = msg.twist.twist.linear.y
        out.twist.twist.angular.z = msg.twist.twist.angular.z
        self._odom_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
