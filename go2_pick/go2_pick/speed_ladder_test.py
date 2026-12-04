#!/usr/bin/env python3
"""Palier de vitesse Go2 sport Move — trouve le min vx qui bouge vraiment l'odom.

Usage (Jetson, eth0 DDS) :
  ros2 run go2_pick speed_ladder_test
  # ou :
  python3 ~/pfe_ws/src/go2_pick/go2_pick/speed_ladder_test.py
"""
from __future__ import annotations

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

try:
    from unitree_api.msg import Request
except ImportError:
    from unitree_go.msg import Request


SPORT = {
    "balance_stand": 1002,
    "stop_move": 1003,
    "recovery_stand": 1006,
    "move": 1008,
}


class SpeedLadder(Node):
    def __init__(self):
        super().__init__("go2_speed_ladder")
        self.declare_parameter("odom_topic", "/utlidar/robot_odom")
        self.declare_parameter("step_sec", 1.5)
        self.declare_parameter("settle_sec", 0.6)
        self.declare_parameter("min_progress_m", 0.03)
        # paliers vx (m/s)
        self.declare_parameter(
            "vx_steps",
            [0.05, 0.08, 0.10, 0.12, 0.15, 0.18, 0.20, 0.25, 0.30, 0.35],
        )
        self.declare_parameter("test_vy", False)

        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.step_sec = float(self.get_parameter("step_sec").value)
        self.settle_sec = float(self.get_parameter("settle_sec").value)
        self.min_progress = float(self.get_parameter("min_progress_m").value)
        raw = self.get_parameter("vx_steps").value
        self.vx_steps = [float(x) for x in raw]
        self.test_vy = bool(self.get_parameter("test_vy").value)

        self.sport_pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.cmd_pub = self.create_publisher(Twist, "/go2/approach_cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/go2/pick_status", 10)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.odom = None
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, qos)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (float(p.x), float(p.y), time.monotonic())

    def send(self, api, params=None):
        msg = Request()
        msg.header.identity.id = int(time.time() * 1000)
        msg.header.identity.api_id = SPORT[api]
        msg.parameter = json.dumps(params) if params is not None else ""
        self.sport_pub.publish(msg)

    def publish_cmd(self, vx, vy=0.0, vz=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(vz)
        self.cmd_pub.publish(t)

    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def wait_odom(self, timeout=5.0):
        t0 = time.monotonic()
        while rclpy.ok() and self.odom is None and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.odom is not None

    def spin_for(self, seconds):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_axis(self, axis="x"):
        """Return first speed that moves >= min_progress_m, or None."""
        found = None
        for speed in self.vx_steps:
            if not self.wait_odom():
                self.status("ladder_fail no_odom")
                return None
            x0, y0, _ = self.odom
            self.status("ladder_%s=%.2f start" % (axis, speed))
            t_end = time.monotonic() + self.step_sec
            while rclpy.ok() and time.monotonic() < t_end:
                if axis == "x":
                    self.send("move", {"x": float(speed), "y": 0.0, "z": 0.0})
                    self.publish_cmd(speed, 0.0, 0.0)
                else:
                    self.send("move", {"x": 0.0, "y": float(speed), "z": 0.0})
                    self.publish_cmd(0.0, speed, 0.0)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.send("stop_move")
            self.publish_cmd(0.0, 0.0, 0.0)
            self.spin_for(self.settle_sec)
            if self.odom is None:
                continue
            x1, y1, _ = self.odom
            prog = math.hypot(x1 - x0, y1 - y0)
            moved = prog >= self.min_progress
            self.status(
                "ladder_%s=%.2f progress=%.3fm %s"
                % (axis, speed, prog, "OK" if moved else "no_move")
            )
            if moved and found is None:
                found = speed
                # continue a bit to show higher steps still work, but record first
        return found

    def run(self):
        self.status("ladder_stand")
        self.send("recovery_stand")
        self.spin_for(3.0)
        self.send("balance_stand")
        self.spin_for(1.5)
        if not self.wait_odom():
            self.status("ladder_fail no_odom")
            return

        min_vx = self.run_axis("x")
        min_vy = None
        if self.test_vy:
            min_vy = self.run_axis("y")

        self.send("stop_move")
        self.publish_cmd(0.0, 0.0, 0.0)
        msg = "ladder_done min_vx=%s min_vy=%s" % (
            ("%.2f" % min_vx) if min_vx is not None else "none",
            ("%.2f" % min_vy) if min_vy is not None else "n/a",
        )
        self.status(msg)
        print(msg, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = SpeedLadder()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send("stop_move")
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
