#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from std_msgs.msg import Bool, Float32


def main():
    rclpy.init()
    n = Node("obs_peek")
    got = {}
    n.create_subscription(
        PoseArray, "/go2/obstacles", lambda m: got.setdefault("pa", m), 10
    )
    n.create_subscription(
        Bool, "/go2/front_blocked", lambda m: got.__setitem__("b", m.data), 10
    )
    n.create_subscription(
        Float32, "/go2/front_clearance", lambda m: got.__setitem__("c", m.data), 10
    )
    t0 = time.time()
    while time.time() - t0 < 5.0 and "pa" not in got:
        rclpy.spin_once(n, timeout_sec=0.2)
    pa = got.get("pa")
    if pa is None:
        print("NO DATA")
    else:
        pts = []
        for p in pa.poses:
            x, y, z = p.position.x, p.position.y, p.position.z
            pts.append((math.hypot(x, y), x, y, z))
        pts.sort()
        near = [p for p in pts if p[0] < 1.5]
        rear = [p for p in pts if p[1] < 0]
        front = [p for p in pts if p[1] >= 0]
        print(
            "n=%d blocked=%s clearance=%s"
            % (len(pts), got.get("b"), got.get("c"))
        )
        print(
            "near<1.5=%d front=%d rear=%d" % (len(near), len(front), len(rear))
        )
        print("closest 40:")
        for r, x, y, z in pts[:40]:
            print("  r=%.2f x=%+.2f y=%+.2f z=%.2f" % (r, x, y, z))
        print("near detail:")
        for r, x, y, z in near:
            print("  r=%.2f x=%+.2f y=%+.2f z=%.2f" % (r, x, y, z))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
