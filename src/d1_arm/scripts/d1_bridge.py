#!/usr/bin/env python3
"""ROS 2 Foxy bridge for the Unitree D1.

Speaks to the `d1 serve` process over localhost. That split keeps the arm's
CycloneDDS out of this process, which already loads ROS 2 Foxy's CycloneDDS.
"""

import json
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

JOINTS = ["d1_J0", "d1_J1", "d1_J2", "d1_J3", "d1_J4", "d1_J5", "d1_J6"]


class D1Link(object):
    def __init__(self, host, port):
        self.host = host
        self.port = int(port)
        self.sock = None
        self.state = None
        self._buf = b""
        self._resp = None
        self._cv = threading.Condition()
        self._io = threading.Lock()
        self._stop = False
        self._thread = threading.Thread(target=self._loop)
        self._thread.daemon = True
        self._thread.start()

    def close(self):
        self._stop = True
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass

    def _loop(self):
        while not self._stop:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
                sock.settimeout(1.0)
            except OSError:
                if self._stop:
                    return
                time.sleep(0.5)
                continue
            self.sock = sock
            self._buf = b""
            try:
                self._read(sock)
            finally:
                self.sock = None
                try:
                    sock.close()
                except OSError:
                    pass

    def _read(self, sock):
        while not self._stop:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not data:
                return
            self._buf += data
            while b"\n" in self._buf:
                raw, self._buf = self._buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if not line:
                    continue
                if line.startswith("STATE "):
                    try:
                        self.state = json.loads(line[6:])
                    except ValueError:
                        pass
                    continue
                with self._cv:
                    self._resp = line
                    self._cv.notify_all()

    def command(self, text, timeout=8.0):
        sock = self.sock
        if sock is None:
            raise RuntimeError("d1 serve n'est pas connecte")
        with self._io:
            with self._cv:
                self._resp = None
            try:
                sock.sendall((text.strip() + "\n").encode("utf-8"))
            except OSError as exc:
                raise RuntimeError("socket: %s" % exc)
            with self._cv:
                ok = self._cv.wait_for(lambda: self._resp is not None, timeout)
                if not ok:
                    raise RuntimeError("pas de reponse de d1 serve")
                resp = self._resp
        if resp.startswith("ERR"):
            raise RuntimeError(resp)
        return resp


class D1Bridge(Node):
    def __init__(self):
        super().__init__("d1_bridge")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 5591)
        self.declare_parameter("stiffness", 5000)
        host = self.get_parameter("host").value
        port = self.get_parameter("port").value
        self.stiffness = int(self.get_parameter("stiffness").value)
        self.link = D1Link(host, port)
        self.joint_pub = self.create_publisher(
            JointState, "/d1/joint_states", qos_profile_sensor_data)
        self.deg_pub = self.create_publisher(
            Float64MultiArray, "/d1/joint_degrees", qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/d1/cmd_degrees", self.on_pose, 10)
        self.create_subscription(Float64MultiArray, "/d1/cmd_joint", self.on_joint, 10)
        self.create_service(SetBool, "/d1/power", self.on_power)
        self.create_service(SetBool, "/d1/enable", self.on_enable)
        self.create_timer(0.1, self.publish_state)
        self.get_logger().info(
            "pont D1 vers %s:%s — commandes en degres sur /d1/cmd_degrees et /d1/cmd_joint"
            % (host, port)
        )

    def publish_state(self):
        state = self.link.state
        if not state or not state.get("ready"):
            return
        angles = state.get("angles") or []
        if len(angles) != 7:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [math.radians(float(a)) for a in angles]
        self.joint_pub.publish(msg)
        deg = Float64MultiArray()
        deg.data = [float(a) for a in angles]
        self.deg_pub.publish(deg)

    def on_pose(self, msg):
        if len(msg.data) != 7:
            self.get_logger().error("/d1/cmd_degrees attend 7 angles en degres")
            return
        # Butées firmware J0..J6 (évite ERR si un client envoie un J6 aberrant).
        lo = [-135.0, -90.0, -90.0, -135.0, -90.0, -135.0, -20.0]
        hi = [135.0, 90.0, 90.0, 135.0, 90.0, 135.0, 50.0]
        vals = []
        for i, v in enumerate(msg.data):
            x = float(v)
            if x < lo[i] or x > hi[i]:
                self.get_logger().warn(
                    "J%d=%.1f hors limites → clamp [%.0f, %.0f]" % (i, x, lo[i], hi[i])
                )
                x = max(lo[i], min(hi[i], x))
            vals.append(x)
        # fpose : ignore le plafond 20° côté serve (la séquence gère le path).
        text = "fpose " + " ".join("%.3f" % v for v in vals)
        self._run(text)

    def on_joint(self, msg):
        if len(msg.data) != 2:
            self.get_logger().error("/d1/cmd_joint attend [id, degres]")
            return
        jid = int(msg.data[0])
        deg = float(msg.data[1])
        lo = [-135.0, -90.0, -90.0, -135.0, -90.0, -135.0, -20.0]
        hi = [135.0, 90.0, 90.0, 135.0, 90.0, 135.0, 50.0]
        if 0 <= jid < 7 and (deg < lo[jid] or deg > hi[jid]):
            self.get_logger().warn(
                "J%d=%.1f hors limites → clamp" % (jid, deg)
            )
            deg = max(lo[jid], min(hi[jid], deg))
        # fjoint : force (plafond 20° ignoré) — utile pour la pince J6.
        self._run("fjoint %d %.3f" % (jid, deg))

    def on_power(self, request, response):
        try:
            self.link.command("power %d" % (1 if request.data else 0))
            response.success = True
            response.message = "power %s" % ("on" if request.data else "off")
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def on_enable(self, request, response):
        try:
            if request.data:
                self.link.command("enable %d" % self.stiffness)
                response.message = "enable %d" % self.stiffness
            else:
                self.link.command("release")
                response.message = "release"
            response.success = True
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _run(self, text):
        try:
            self.link.command(text)
            self.get_logger().info(text)
        except RuntimeError as exc:
            self.get_logger().error("%s" % exc)


def main():
    rclpy.init()
    node = D1Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.link.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
