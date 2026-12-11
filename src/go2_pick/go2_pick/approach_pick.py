#!/usr/bin/env python3
"""Approach a detected object then run d1_sequence_v2.

Host (Jazzy) sends UDP JSON on :5010 (typed DDS Jazzy↔Foxy is unreliable):

  {"type":"pick","x":0.1,"y":0.0,"z":0.8,"label":"bottle","conf":0.7}

Coordinates are in camera_color_optical_frame (X right, Y down, Z forward).
The dog stops to the LEFT of the object so the D1 arm (grab J0≈+85°) reaches it
from the right side of the body.

Drive logic mirrored from go2_patrol_control/path_follower.py (sport Move + odom).
"""
from __future__ import annotations

import json
import math
import os
import socket
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray, String

try:
    from unitree_api.msg import Request
except ImportError:
    from unitree_go.msg import Request


SPORT_API = {
    "damp": 1001,
    "balance_stand": 1002,
    "stop_move": 1003,
    "stand_up": 1004,
    "stand_down": 1005,
    "recovery_stand": 1006,
    "move": 1008,
    "sit": 1009,
    "rise_sit": 1010,
}

# Pose HOME (d1_sequence_v2) — skip reset si déjà proche
HOME_DEG = [0.6, -87.4, 90.0, 3.1, 11.9, -5.6, 17.0]
HOME_TOL_DEG = 12.0


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q):
    norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if norm < 1e-9:
        return None
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def optical_to_base(x, y, z, tx=0.30, ty=0.0, tz=0.08):
    """camera_color_optical → base_link (same RPY as perception TF: -90,0,-90).

    R: (x,y,z)_opt → (z, -x, -y)_base
    """
    return (tx + z, ty - x, tz - y)


class ApproachPick(Node):
    def __init__(self):
        super().__init__("go2_approach_pick")
        p = self.declare_parameter

        self.udp_port = int(p("udp_port", 5010).value)
        self.status_host = str(p("status_host", "10.42.0.199").value)
        self.status_udp_port = int(p("status_udp_port", 5011).value)
        self.gui_udp_port = int(p("gui_udp_port", 5005).value)
        self.cmd_vel_udp_port = int(p("cmd_vel_udp_port", 5014).value)
        self.odom_topic = str(p("odom_topic", "/utlidar/robot_odom").value)
        self.auto_stand = bool(p("auto_stand", True).value)
        # Reset HOME au démarrage → joints connus, évite dérive J3/J4 quand on bouge J1.
        self.reset_arm_on_start = bool(p("reset_arm_on_start", True).value)
        rate_hz = float(p("rate_hz", 20.0).value)

        # Desired object pose in base_link once parked.
        # Bras grab à droite → objet en base -Y. reach_y = cible préférée si trop centré.
        # Si l'objet est déjà assez à droite (y <= reach_y_min), on ne crab pas plus à gauche.
        self.reach_x = float(p("reach_x", 0.09).value)
        self.reach_y = float(p("reach_y", -0.45).value)
        # Déjà assez à droite (un peu avant la cible) → pas de crab supplémentaire
        self.reach_y_min = float(p("reach_y_min", -0.35).value)
        self.cam_tx = float(p("cam_tx", 0.30).value)
        self.cam_ty = float(p("cam_ty", 0.0).value)
        self.cam_tz = float(p("cam_tz", 0.08).value)

        self.g_max_vx = float(p("goal_max_vx", 0.35).value)
        self.g_max_vy = float(p("goal_max_vy", 0.35).value)
        self.g_max_vz = float(p("goal_max_vz", 0.55).value)
        self.kp_lin = float(p("kp_lin", 1.0).value)
        self.kp_ang = float(p("kp_ang", 1.5).value)
        self.pos_tol = float(p("pos_tol", 0.05).value)
        self.yaw_tol = float(p("yaw_tol", 0.18).value)
        self.near_dist = float(p("near_dist", 0.50).value)
        self.turn_first = float(p("turn_first", 0.55).value)
        # Crab d'abord : pas d'avance X tant que |ey| > side_first (évite de coller à l'objet).
        self.side_first = float(p("side_first", 0.30).value)
        # Mesuré live speed_ladder_test :
        #   vx≤0.15 no_move, vx≥0.18 OK
        #   |vy|≤0.20 no_move (souvent), |vy|≥0.22/+ 0.25/− OK → floor 0.25
        self.min_vx = float(p("min_vx", 0.18).value)
        self.min_vy = float(p("min_vy", 0.25).value)
        self.near_max_vx = float(p("near_max_vx", 0.22).value)
        self.near_max_vy = float(p("near_max_vy", 0.30).value)
        # ensure g_max_vy can exceed min_vy floor
        if self.g_max_vy < self.min_vy:
            self.g_max_vy = self.min_vy
        self.goal_timeout = float(p("goal_timeout", 45.0).value)
        self.odom_timeout = float(p("odom_timeout", 0.5).value)
        self.max_goal_dist = float(p("max_goal_dist", 8.0).value)

        self.run_sequence = bool(p("run_sequence", True).value)
        self.sequence_script = str(
            p(
                "sequence_script",
                "/home/unitree/pfe_ws/src/arm/d1_sequence_v2.py",
            ).value
        )
        # Après grab : recul + vérif caméra host → deposit ou retry
        self.verify_enable = bool(p("verify_enable", True).value)
        self.verify_backoff_m = float(p("verify_backoff_m", 1.5).value)
        self.max_pick_attempts = int(p("max_pick_attempts", 2).value)
        # Soft-lock breaker : pas de verify_result host → abandon + patrouille
        self.verify_timeout_sec = float(p("verify_timeout_sec", 12.0).value)
        # Pick auto seulement pendant une patrouille active (/go2/patrol_active)
        self.require_patrol = bool(p("require_patrol", True).value)
        # Place à côté de l'objet (gauche) avant d'approcher — pas un bulle 0.75 m partout
        self.side_check = bool(p("side_check", True).value)
        # Largeur libre requise à gauche de l'objet pour ranger le chien
        self.side_clearance = float(p("side_clearance", 0.75).value)
        # Ignore cluster lidar du déchet (+ marge autour)
        self.side_ignore_obj_r = float(p("side_ignore_obj_r", 0.55).value)
        # Demi-largeur corps au parking (ne pas confondre avec side_clearance)
        self.side_body_half = float(p("side_body_half", 0.35).value)

        self.pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.status_pub = self.create_publisher(String, "/go2/pick_status", 10)
        self.busy_pub = self.create_publisher(Bool, "/go2/pick_busy", 10)
        # Pas /cmd_vel : réservé au teleop (sinon conflit avec path_follower)
        self.cmd_vel_pub = self.create_publisher(Twist, "/go2/cmd_vel", 10)

        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, odom_qos)
        self.create_subscription(String, "/go2_cmd", self.on_go2_cmd, 10)
        self.create_subscription(Bool, "/go2/arm_reset", self.on_arm_reset, 10)
        _patrol_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, "/go2/patrol_active", self.on_patrol_active, _patrol_qos
        )
        # Même QoS que d1_bridge (BEST_EFFORT) sinon pas de FB → skip reset à tort
        self.create_subscription(
            Float64MultiArray,
            "/d1/joint_degrees",
            self.on_arm_fb,
            qos_profile_sensor_data,
        )
        self.create_subscription(PoseArray, "/go2/obstacles", self.on_obstacles, 10)

        self.odom = None
        self.odom_time = 0.0
        self.enabled = False
        self.was_moving = False
        self._arm_deg = None
        self._arm_deg_time = 0.0
        self._patrol_active = False
        self._obstacles_bl = []  # [(x,y), ...] base_link

        self.sequence = []
        self.seq_idx = 0
        self.seq_deadline = None

        self.goal = None  # (gx, gy, gyaw)
        self.phase = None
        self.goal_start = 0.0
        self.busy = False
        self._arm_proc = None
        self._pick_busy_msg = False
        # Hold patrouille pendant validation caméra (avant confirm / pick)
        self._validate_hold = False
        # Objet caméra en odom → prior J0 bras après approche
        self._obj_odom = None  # (wx, wy, wz) | None
        self._obj_label = "?"
        self._arm_phase = None  # "grab" | "deposit" | "home" | None
        self._drive_mode = "approach"  # "approach" | "backoff"
        self._awaiting_verify = False
        self._awaiting_verify_t0 = 0.0
        self._pick_attempt = 0
        self._pending_retry = False  # après HOME → re-approche

        self._udp_lock = threading.Lock()
        self._udp_pending = None
        self._udp_stop = False
        self._udp_sock = None
        self._status_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp_thread = threading.Thread(target=self._udp_loop, name="pick_udp")
        self._udp_thread.daemon = True
        self._udp_thread.start()

        self.create_timer(1.0 / rate_hz, self.tick)
        self.get_logger().info(
            "pick UDP :%d · reach=(%.2f, %.2f) · sequence=%s · reset_arm=%s"
            % (
                self.udp_port,
                self.reach_x,
                self.reach_y,
                self.run_sequence,
                self.reset_arm_on_start,
            )
        )
        if self.auto_stand:
            self.start_stand_sequence()
        elif self.reset_arm_on_start:
            # Attendre un peu le feedback bras pour skip si déjà HOME
            self._pending_boot_home = True
            self._boot_home_deadline = time.monotonic() + 2.0
        else:
            self.enabled = True

    def on_arm_fb(self, msg):
        if len(msg.data) < 7:
            return
        self._arm_deg = [float(x) for x in msg.data[:7]]
        self._arm_deg_time = time.monotonic()

    def on_obstacles(self, msg):
        pts = []
        for pose in msg.poses:
            pts.append((float(pose.position.x), float(pose.position.y)))
        self._obstacles_bl = pts

    def _arm_already_home(self):
        if self._arm_deg is None:
            return False
        if time.monotonic() - self._arm_deg_time > 1.5:
            return False
        err = max(abs(self._arm_deg[i] - HOME_DEG[i]) for i in range(6))
        return err <= HOME_TOL_DEG

    def send(self, api_name, params=None):
        msg = Request()
        msg.header.identity.id = int(time.time() * 1000)
        msg.header.identity.api_id = SPORT_API[api_name]
        msg.parameter = json.dumps(params) if params is not None else ""
        self.pub.publish(msg)

    def set_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info("[pick] %s" % text)
        try:
            payload = json.dumps(
                {"type": "pick_status", "status": text}, separators=(",", ":")
            ).encode("utf-8")
            self._status_tx.sendto(
                payload, (self.status_host, self.status_udp_port)
            )
        except OSError:
            pass

    def _emit_cmd_vel(self, vx, vy, vz):
        """Publie /cmd_vel + UDP JSON type=cmd_vel → PC (:5005 GUI + :5014 ROS)."""
        vx, vy, vz = float(vx), float(vy), float(vz)
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = vz
        self.cmd_vel_pub.publish(msg)
        try:
            payload = json.dumps(
                {"type": "cmd_vel", "vx": vx, "vy": vy, "vz": vz},
                separators=(",", ":"),
                allow_nan=False,
            ).encode("utf-8")
            self._status_tx.sendto(payload, (self.status_host, self.gui_udp_port))
            self._status_tx.sendto(payload, (self.status_host, self.cmd_vel_udp_port))
        except (OSError, ValueError):
            pass

    def _set_pick_busy(self, busy, force=False):
        busy = bool(busy)
        if not force and busy == self._pick_busy_msg:
            return
        self._pick_busy_msg = busy
        self.busy_pub.publish(Bool(data=busy))

    def start_stand_sequence(self):
        self.cancel_goal("canceled")
        self.enabled = False
        self.was_moving = False
        self.sequence = [("recovery_stand", 3.0), ("balance_stand", 1.5)]
        self.seq_idx = 0
        self.seq_deadline = None
        self.get_logger().info("séquence mise debout…")

    def cancel_goal(self, status=None):
        had = (
            self.goal is not None
            or self.busy
            or self._awaiting_verify
        )
        self.goal = None
        self.phase = None
        self.busy = False
        self._awaiting_verify = False
        self._drive_mode = "approach"
        self._validate_hold = False
        # Ne libère le hold patrouille que si le bras n'est pas en cours
        if self._arm_proc is None or self._arm_proc.poll() is not None:
            self._set_pick_busy(False, force=True)
        if had and status:
            self.set_status(status)

    def on_odom(self, msg):
        pos = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if yaw is None:
            return
        self.odom = (float(pos.x), float(pos.y), yaw)
        self.odom_time = time.monotonic()
        # Stream odom to host tracker (pick_trigger) so tracks survive motion / FOV loss.
        now = self.odom_time
        if now - getattr(self, "_last_odom_udp", 0.0) >= 0.1:
            self._last_odom_udp = now
            try:
                payload = json.dumps(
                    {
                        "type": "odom_pose",
                        "x": self.odom[0],
                        "y": self.odom[1],
                        "theta": self.odom[2],
                    },
                    separators=(",", ":"),
                ).encode("utf-8")
                self._status_tx.sendto(
                    payload, (self.status_host, self.status_udp_port)
                )
            except OSError:
                pass

    def on_go2_cmd(self, msg):
        name = msg.data.strip().lower()
        if name in ("cancel", "cancel_goal", "cancel_pick"):
            self.cancel_goal("canceled")
            if self.was_moving:
                self.send("stop_move")
                self.was_moving = False
            return
        if name == "stand":
            self.start_stand_sequence()
            return
        if name in ("arm_reset", "home", "reset_arm"):
            self._start_home_sequence()

    def on_patrol_active(self, msg):
        active = bool(msg.data)
        if active == self._patrol_active:
            return
        self._patrol_active = active
        # Miroir host (pick_trigger) — DDS Foxy↔Jazzy peu fiable
        try:
            payload = json.dumps(
                {"type": "patrol_active", "active": active},
                separators=(",", ":"),
            ).encode("utf-8")
            self._status_tx.sendto(
                payload, (self.status_host, self.status_udp_port)
            )
        except OSError:
            pass

    def on_arm_reset(self, msg):
        if msg.data:
            self._start_home_sequence()

    def _udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", self.udp_port))
        except OSError as exc:
            self.get_logger().error("bind UDP :%d : %s" % (self.udp_port, exc))
            sock.close()
            return
        sock.settimeout(0.5)
        self._udp_sock = sock
        self.get_logger().info("écoute UDP pick 0.0.0.0:%d" % self.udp_port)
        while not self._udp_stop:
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                self.get_logger().warn("UDP pick invalide de %s : %s" % (addr, exc))
                continue
            with self._udp_lock:
                self._udp_pending = payload
            self.get_logger().info("UDP pick de %s" % (addr[0],))
        try:
            sock.close()
        except OSError:
            pass

    def _drain_udp(self):
        with self._udp_lock:
            data = self._udp_pending
            self._udp_pending = None
        if data is not None:
            self.handle_pick(data)

    def _enter_validate_hold(self):
        """Stop + hold patrouille le temps de confirmer la détection."""
        if self.require_patrol and not self._patrol_active:
            self.set_status("rejected_no_patrol")
            return
        if self.busy or self.goal is not None:
            return
        if self._arm_proc is not None and self._arm_proc.poll() is None:
            return
        self._validate_hold = True
        self._set_pick_busy(True)
        if self.was_moving:
            self.send("stop_move")
            self.was_moving = False
        self._emit_cmd_vel(0.0, 0.0, 0.0)
        self.set_status("validating")

    def _release_validate_hold(self, status="validate_failed"):
        """Reprend la patrouille si on n'a pas enchaîné sur un pick."""
        if self.busy or self.goal is not None:
            return
        if self._arm_proc is not None and self._arm_proc.poll() is None:
            return
        if not self._validate_hold and not self._pick_busy_msg:
            return
        self._validate_hold = False
        self._set_pick_busy(False, force=True)
        self.set_status(status)

    def _is_object_cluster(self, ox, oy, obj_xy=None):
        """Ignore le cluster lidar du déchet cible."""
        if obj_xy is None:
            if self._obj_odom is None or self.odom is None:
                return False
            bx, by, _bz = self._obj_prior_base()
            obj_xy = (bx, by)
        return math.hypot(ox - obj_xy[0], oy - obj_xy[1]) <= self.side_ignore_obj_r

    def _parking_side_blocked(self, bx, by, by_target):
        """True s'il n'y a pas la place de se ranger à GAUCHE de l'objet.

        Au parking (goal base) : objet ≈ (reach_x, by_target≈-0.45), chien à (0,0).
        On ne regarde QUE le créneau objet → +Y (côté rangement), pas un
        corridor |y|<0.75 m qui refusait tous les picks indoor.
        """
        if not self.side_check or not self._obstacles_bl:
            return False, None
        dx_b = bx - self.reach_x
        dy_b = by - by_target
        obj_xy = (bx, by)
        obj_gx = self.reach_x
        obj_gy = by_target
        # Créneau : de l'objet vers la gauche (+Y), largeur side_clearance
        # Le chien s'y place (centre à y=0, soit ≈ |by_target| à gauche de l'objet).
        slot_x0 = obj_gx - 0.20
        slot_x1 = obj_gx + 0.50
        slot_y0 = obj_gy + 0.15  # juste à gauche de l'objet
        slot_y1 = obj_gy + self.side_clearance
        # Empreinte corps au parking (serrée) — mur collé au chien
        body_x0, body_x1 = -0.15, 0.40
        body_y0, body_y1 = -self.side_body_half, self.side_body_half

        for ox, oy in self._obstacles_bl:
            if self._is_object_cluster(ox, oy, obj_xy):
                continue
            gx = ox - dx_b
            gy = oy - dy_b
            # Toujours ignorer le voisinage objet en frame goal
            if math.hypot(gx - obj_gx, gy - obj_gy) <= self.side_ignore_obj_r:
                continue
            in_slot = slot_x0 <= gx <= slot_x1 and slot_y0 <= gy <= slot_y1
            in_body = body_x0 <= gx <= body_x1 and body_y0 <= gy <= body_y1
            if in_slot or in_body:
                return True, (gx, gy)
        return False, None

    def _reject_side_blocked(self, detail=""):
        """Annule l'approche : pas la place → reprise patrouille (autre sens)."""
        if self.was_moving:
            self.send("stop_move")
            self.was_moving = False
        self._emit_cmd_vel(0.0, 0.0, 0.0)
        self.goal = None
        self.phase = None
        self.busy = False
        self._awaiting_verify = False
        self._drive_mode = "approach"
        self._validate_hold = False
        # force=True : path_follower reprend même si déjà False raté
        self._set_pick_busy(False, force=True)
        self.enabled = True
        msg = "rejected_side_blocked"
        if detail:
            msg = "%s %s" % (msg, detail)
        self.set_status(msg)

    def handle_pick(self, data):
        if not isinstance(data, dict):
            return
        typ = str(data.get("type") or "pick").lower()
        if typ in ("cancel", "cancel_pick"):
            self._validate_hold = False
            self.cancel_goal("canceled")
            return
        if typ in ("estop", "emergency_stop"):
            self._emergency_stop()
            return
        if typ in ("arm_reset", "home", "reset_arm"):
            self._start_home_sequence()
            return
        if typ in ("validate_hold", "hold_validate"):
            self._enter_validate_hold()
            return
        if typ in ("validate_release", "release_validate"):
            self._release_validate_hold("validate_failed")
            return
        if typ in ("verify_result", "verify"):
            self._handle_verify_result(data)
            return
        if typ not in ("pick", "approach_pick", "sequence"):
            self.get_logger().warn("UDP type inconnu: %s" % typ)
            return
        if self.busy or self.goal is not None or self._awaiting_verify:
            self.set_status("busy")
            return
        if self.require_patrol and not self._patrol_active:
            self.set_status("rejected_no_patrol")
            return
        if self.odom is None:
            self.set_status("rejected_no_odom")
            return
        if not self.enabled:
            self.set_status("rejected_not_ready")
            return

        try:
            cx = float(data["x"])
            cy = float(data["y"])
            cz = float(data["z"])
        except (KeyError, TypeError, ValueError):
            self.set_status("rejected_bad_xyz")
            return

        label = str(data.get("label") or "?")
        conf = float(data.get("conf") or 0.0)
        frame = str(data.get("frame_id") or "camera_color_optical_frame").lower()
        if frame in ("base_link", "base", "odom_base"):
            bx, by, bz = cx, cy, cz
        else:
            bx, by, bz = optical_to_base(
                cx, cy, cz, self.cam_tx, self.cam_ty, self.cam_tz
            )

        # Parking latéral adaptatif (évite d'aller à gauche quand l'objet est déjà à droite).
        # - objet déjà assez à droite (by <= reach_y_min) → garder by
        # - sinon viser reach_y (typ. -1.0) pour placer le chien à gauche de l'objet
        if by <= self.reach_y_min:
            by_target = by
        else:
            by_target = self.reach_y
        blocked, hit = self._parking_side_blocked(bx, by, by_target)
        if blocked:
            detail = ""
            if hit is not None:
                detail = "obst=(%.2f,%.2f)" % (hit[0], hit[1])
            self._obj_odom = None
            self._reject_side_blocked(detail)
            return
        dx_b = bx - self.reach_x
        dy_b = by - by_target
        ox, oy, oyaw = self.odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        gx = ox + c * dx_b - s * dy_b
        gy = oy + s * dx_b + c * dy_b
        # Objet en odom (mémoire cam → prior J0 après approche)
        self._obj_odom = (
            ox + c * bx - s * by,
            oy + s * bx + c * by,
            float(bz),
        )
        self._obj_label = label
        # Pas de cap imposé (gyaw=None) : translation vx/vy seule, sinon spin sur place.

        dist = math.hypot(gx - ox, gy - oy)
        if dist > self.max_goal_dist:
            self.set_status("rejected_far dist=%.2f" % dist)
            return

        # Hold patrouille AVANT tout Move (évite conflit sport)
        self._validate_hold = False  # pick prend le relais du hold validation
        self._set_pick_busy(True)
        self._pick_attempt = 1
        self._awaiting_verify = False
        self._drive_mode = "approach"
        # Ré-asser balance avant Move (sinon Go2 ignore parfois la loco).
        self.send("balance_stand")
        self.goal = (gx, gy, None)
        self.phase = "drive"
        self.goal_start = time.monotonic()
        self.busy = True
        self.set_status(
            "approaching label=%s conf=%.2f dist=%.2f obj_base=(%.2f,%.2f) "
            "y_target=%.2f delta=(%.2f,%.2f) attempt=%d"
            % (label, conf, dist, bx, by, by_target, dx_b, dy_b, self._pick_attempt)
        )

    def odom_is_fresh(self, now):
        return self.odom is not None and (now - self.odom_time) < self.odom_timeout

    def goal_step(self, now):
        zero = (0.0, 0.0, 0.0)
        if not self.odom_is_fresh(now):
            self.cancel_goal("odom_lost")
            return zero
        if now - self.goal_start > self.goal_timeout:
            self.cancel_goal("timeout")
            return zero

        x, y, yaw = self.odom
        gx, gy, _gyaw = self.goal
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)

        if dist <= self.pos_tol:
            self._goal_reached()
            return zero

        # Holonome : erreur en base_link, pas de rotation vers le but (évite le spin).
        c, s = math.cos(yaw), math.sin(yaw)
        ex = c * dx + s * dy
        ey = -s * dx + c * dy
        near = dist < self.near_dist
        max_vx = self.near_max_vx if near else self.g_max_vx
        max_vy = self.near_max_vy if near else self.g_max_vy

        def _floor(v, vmin):
            if abs(v) < 1e-4:
                return 0.0
            if abs(v) < vmin:
                return math.copysign(vmin, v)
            return v

        # 1) Décalage Y d'abord (chien à gauche) — sinon vx domine et on colle à l'objet.
        if abs(ey) > self.side_first:
            vy = clamp(self.kp_lin * ey, max_vy)
            vy = _floor(vy, min(self.min_vy, max_vy))
            return (0.0, vy, 0.0)

        vx = clamp(self.kp_lin * ex, max_vx)
        vy = clamp(self.kp_lin * ey, max_vy)
        # Toujours un plancher hors pos_tol — sinon Go2 ignore le Move (~0.06).
        vx = _floor(vx, min(self.min_vx, max_vx))
        vy = _floor(vy, min(self.min_vy, max_vy))
        return (vx, vy, 0.0)

    def _obj_prior_base(self):
        """Pose objet caméra en base_link courant (après approche)."""
        if self._obj_odom is None or self.odom is None:
            # Fallback parking nominal (devant / droite bras)
            return (self.reach_x, self.reach_y, 0.12)
        wx, wy, wz = self._obj_odom
        ox, oy, oyaw = self.odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = wx - ox, wy - oy
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        return (float(bx), float(by), float(wz))

    def _goal_reached(self):
        self.goal = None
        self.phase = None
        if self.was_moving:
            self.send("stop_move")
            self.was_moving = False
        if self._drive_mode == "backoff":
            self._drive_mode = "approach"
            self.busy = True
            self.enabled = True
            self._awaiting_verify = True
            self._awaiting_verify_t0 = time.monotonic()
            self._set_pick_busy(True)
            self.set_status("verify_ready")
            return
        self.set_status("approach_done")
        if self.run_sequence:
            self._start_grab_sequence()
        else:
            self.busy = False
            self.set_status("idle")

    def _grab_extra_args(self):
        bx, by, bz = self._obj_prior_base()
        self.get_logger().info(
            "cam prior base=(%.2f, %.2f, %.2f) label=%s attempt=%d"
            % (bx, by, bz, self._obj_label, self._pick_attempt)
        )
        return [
            "--phase",
            "grab",
            "--prior-x",
            "%.3f" % bx,
            "--prior-y",
            "%.3f" % by,
            "--prior-z",
            "%.3f" % bz,
        ]

    def _start_grab_sequence(self):
        if not self.verify_enable:
            # Legacy: full grab+deposit in one shot
            bx, by, bz = self._obj_prior_base()
            self._start_arm_sequence(
                extra_args=[
                    "--prior-x",
                    "%.3f" % bx,
                    "--prior-y",
                    "%.3f" % by,
                    "--prior-z",
                    "%.3f" % bz,
                ],
                status="sequence_start",
                arm_phase="full",
            )
            return
        self._start_arm_sequence(
            extra_args=self._grab_extra_args(),
            status="sequence_grab_start",
            arm_phase="grab",
        )

    def _start_deposit_sequence(self):
        self._start_arm_sequence(
            extra_args=["--phase", "deposit", "--no-lie"],
            status="sequence_deposit_start",
            arm_phase="deposit",
        )

    def _start_backoff(self):
        """Recule verify_backoff_m en base -X puis status=verify_ready."""
        if self.odom is None:
            self.set_status("verify_no_odom")
            self._awaiting_verify = True
            self._awaiting_verify_t0 = time.monotonic()
            self.set_status("verify_ready")
            return
        ox, oy, oyaw = self.odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        back = -abs(self.verify_backoff_m)
        gx = ox + c * back
        gy = oy + s * back
        self.send("balance_stand")
        self._drive_mode = "backoff"
        self.goal = (gx, gy, None)
        self.phase = "drive"
        self.goal_start = time.monotonic()
        self.busy = True
        self.enabled = True
        self._set_pick_busy(True)
        self.set_status(
            "verify_backoff %.2fm attempt=%d"
            % (self.verify_backoff_m, self._pick_attempt)
        )

    def _retry_approach_from_memory(self):
        """2ᵉ tentative : re-approche l'objet mémorisé en odom puis grab."""
        if self._obj_odom is None or self.odom is None:
            self.set_status("verify_retry_no_pose")
            self._fail_pick()
            return
        self._pick_attempt += 1
        wx, wy, wz = self._obj_odom
        ox, oy, oyaw = self.odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        dx, dy = wx - ox, wy - oy
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        if by <= self.reach_y_min:
            by_target = by
        else:
            by_target = self.reach_y
        blocked, hit = self._parking_side_blocked(bx, by, by_target)
        if blocked:
            detail = "retry"
            if hit is not None:
                detail = "retry obst=(%.2f,%.2f)" % (hit[0], hit[1])
            self._reject_side_blocked(detail)
            return
        dx_b = bx - self.reach_x
        dy_b = by - by_target
        gx = ox + c * dx_b - s * dy_b
        gy = oy + s * dx_b + c * dy_b
        self._awaiting_verify = False
        self._drive_mode = "approach"
        self.send("balance_stand")
        self.goal = (gx, gy, None)
        self.phase = "drive"
        self.goal_start = time.monotonic()
        self.busy = True
        self.enabled = True
        self._set_pick_busy(True)
        self.set_status(
            "approaching_retry attempt=%d dist=%.2f"
            % (self._pick_attempt, math.hypot(gx - ox, gy - oy))
        )

    def _kill_arm_proc(self):
        proc = self._arm_proc
        if proc is None:
            return
        if proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
            try:
                proc.wait(timeout=2.0)
            except Exception:
                try:
                    proc.kill()
                except OSError:
                    pass
        self._arm_proc = None
        self._arm_phase = None

    def _emergency_stop(self):
        """GUI/link-loss estop : stop pick, reset bras HOME (couché = path_follower)."""
        self._kill_arm_proc()
        self._awaiting_verify = False
        self._awaiting_verify_t0 = 0.0
        self._validate_hold = False
        self.goal = None
        self.phase = None
        self.busy = False
        self.enabled = False
        if self.was_moving:
            try:
                self.send("stop_move")
            except Exception:
                pass
            self.was_moving = False
        self._emit_cmd_vel(0.0, 0.0, 0.0)
        self._set_pick_busy(False, force=True)
        self.set_status("estop")
        try:
            self._start_home_sequence()
        except Exception:
            pass

    def _fail_pick(self, status="pick_failed"):
        self._awaiting_verify = False
        self._awaiting_verify_t0 = 0.0
        self.busy = False
        self.enabled = True
        self._set_pick_busy(False, force=True)
        self.set_status(status)
        # Bras HOME sans lâcher forcé — dépose échouée côté CSV host
        try:
            self._start_home_sequence()
        except Exception:
            pass

    def _poll_verify_watchdog(self, now):
        """Si le host ne répond pas (UDP/IP), ne pas rester soft-lock pick_busy."""
        if not self._awaiting_verify:
            return
        if self.verify_timeout_sec <= 0.0:
            return
        t0 = self._awaiting_verify_t0 or now
        if (now - t0) < self.verify_timeout_sec:
            return
        self.get_logger().warn(
            "verify_timeout %.1fs — abandon observation, reprise patrouille"
            % self.verify_timeout_sec
        )
        self._fail_pick("verify_timeout")

    def _handle_verify_result(self, data):
        if not self._awaiting_verify:
            self.get_logger().warn("verify_result ignoré (pas en attente)")
            return
        result = str(data.get("result") or "").lower()
        self._awaiting_verify = False
        self._awaiting_verify_t0 = 0.0
        if result in ("ok", "success", "gone"):
            # Objet disparu → deposit inchangé (bras déjà au-dessus panier)
            self._pending_retry = False
            self.set_status("verify_ok — deposit")
            self._start_deposit_sequence()
        elif result in ("retry", "still_there"):
            if self._pick_attempt >= self.max_pick_attempts:
                self._pending_retry = False
                self.set_status("verify_fail_max_attempts")
                self._fail_pick("pick_failed")
            else:
                # Nouvelle tentative : reset bras HOME puis re-approche
                self._pending_retry = True
                self.set_status("verify_retry_home")
                self._start_home_sequence()
        else:
            self._pending_retry = False
            self.set_status("verify_fail")
            self._fail_pick("pick_failed")

    def _start_arm_sequence(self, extra_args=None, status="sequence_start", arm_phase="grab"):
        script = self.sequence_script
        if not os.path.isfile(script):
            self.set_status("sequence_missing %s" % script)
            self.busy = False
            self._set_pick_busy(False)
            return
        self._arm_phase = arm_phase
        self._set_pick_busy(True)
        self.set_status(status)
        self.enabled = False  # freeze Move while arm runs
        cmd = ["python3", script] + list(extra_args or [])
        try:
            self._arm_proc = subprocess.Popen(
                cmd,
                cwd=os.path.dirname(script) or ".",
            )
        except OSError as exc:
            self.set_status("sequence_fail %s" % exc)
            self.busy = False
            self.enabled = True
            self._set_pick_busy(False)
            self._arm_phase = None
            return
        self._arm_deadline = time.monotonic() + 300.0

    def _start_home_sequence(self):
        """Annule l'approche et ramène le bras à la pose départ (skip si déjà HOME)."""
        if self._arm_proc is not None and self._arm_proc.poll() is None:
            # Pendant estop on a déjà kill ; sinon attendre
            self.set_status("busy_arm")
            return
        if self._arm_already_home():
            self.set_status("arm_already_home — skip reset")
            if self._pending_retry:
                self._pending_retry = False
                self._retry_approach_from_memory()
                return
            self.busy = False
            self._set_pick_busy(False, force=True)
            return
        self.cancel_goal("canceled_for_home")
        if self.was_moving:
            self.send("stop_move")
            self.was_moving = False
        self.busy = True
        self._start_arm_sequence(
            extra_args=["--home"],
            status="arm_reset_start",
            arm_phase="home",
        )

    def _poll_arm(self, now):
        proc = self._arm_proc
        if proc is None:
            return
        ret = proc.poll()
        if ret is None:
            if now > getattr(self, "_arm_deadline", now + 1):
                proc.terminate()
                self.set_status("sequence_timeout")
                self._arm_proc = None
                self._pending_retry = False
                self.busy = False
                self.enabled = True
                self._set_pick_busy(False)
            return
        self._arm_proc = None
        phase = self._arm_phase
        self._arm_phase = None
        if ret != 0:
            self._pending_retry = False
            self.busy = False
            self.enabled = True
            self._set_pick_busy(False)
            self.set_status("sequence_exit %d" % ret)
            return
        if phase == "grab" and self.verify_enable:
            # Bras déjà raised over basket dans d1 grab → recul + vérif
            self.set_status("grab_done")
            self._start_backoff()
            return
        if phase == "home" and self._pending_retry:
            self._pending_retry = False
            self.set_status("verify_retry_after_home")
            self._retry_approach_from_memory()
            return
        if phase == "deposit" or phase == "full" or not self.verify_enable:
            self.busy = False
            self.enabled = True
            self._set_pick_busy(False)
            self.set_status("sequence_done")
            return
        self.busy = False
        self.enabled = True
        self._set_pick_busy(False)
        self.set_status("sequence_done")

    def tick(self):
        self._drain_udp()
        now = time.monotonic()
        self._poll_arm(now)
        self._poll_verify_watchdog(now)

        # Boot : skip reset seulement si FB dit déjà HOME ; sinon reset (même sans FB)
        if getattr(self, "_pending_boot_home", False):
            ready = self._arm_deg is not None or now >= self._boot_home_deadline
            if ready:
                self._pending_boot_home = False
                self.reset_arm_on_start = False
                if self._arm_already_home():
                    self.set_status("arm_already_home — skip boot reset")
                    self.enabled = True
                    self._set_pick_busy(False)
                else:
                    if self._arm_deg is None:
                        self.set_status("arm_fb_missing — boot reset anyway")
                    self._start_home_sequence()
            return

        if self.seq_idx < len(self.sequence):
            name, duration = self.sequence[self.seq_idx]
            if self.seq_deadline is None:
                self.send(name)
                self.seq_deadline = now + duration
            elif now >= self.seq_deadline:
                self.seq_idx += 1
                self.seq_deadline = None
                if self.seq_idx >= len(self.sequence):
                    if self.reset_arm_on_start:
                        self.reset_arm_on_start = False
                        self.get_logger().info("stand OK → reset bras HOME")
                        self._start_home_sequence()
                    else:
                        self.enabled = True
                        self.get_logger().info("robot prêt (pick)")
            return

        if not self.enabled:
            return

        if self.goal is not None:
            vx, vy, vz = self.goal_step(now)
        else:
            vx = vy = vz = 0.0

        self._emit_cmd_vel(vx, vy, vz)

        moving = any(abs(v) > 1e-3 for v in (vx, vy, vz))
        if moving:
            self.send("move", {"x": float(vx), "y": float(vy), "z": float(vz)})
            self.was_moving = True
        elif self.was_moving:
            self.send("stop_move")
            self.was_moving = False


def main(args=None):
    rclpy.init(args=args)
    node = ApproachPick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._udp_stop = True
        if node._udp_sock is not None:
            try:
                node._udp_sock.close()
            except OSError:
                pass
        try:
            node._status_tx.close()
        except OSError:
            pass
        if node._arm_proc is not None and node._arm_proc.poll() is None:
            try:
                node._arm_proc.terminate()
            except OSError:
                pass
        try:
            node.send("stop_move")
            time.sleep(0.1)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
