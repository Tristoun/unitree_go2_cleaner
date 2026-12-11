#!/usr/bin/env python3
"""Follow a patrol path sent by the host GUI as UDP JSON.

Jazzy→Foxy typed DDS (std_msgs/String) cannot deserialize across distros.
The GUI therefore sends the path over WiFi UDP (default port 5006):

    {"type":"path","frame_id":"map","seq":1,"poses":[{"x":0,"y":0,"theta":0}, ...]}

Drive stack from command_pro.py: /utlidar/robot_odom → sport Move.
Teleop /cmd_vel cancels the path. /go2_cmd cancel|stand.
"""
import json
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String

try:
    from unitree_api.msg import Request
except ImportError:
    from unitree_go.msg import Request

try:
    from unitree_go.msg import SportModeState
except ImportError:
    SportModeState = None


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

KEEPS_MOVE_ENABLED = {"balance_stand", "recovery_stand", "stop_move"}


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


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class PathFollower(Node):
    def __init__(self):
        super().__init__("go2_path_follower")
        p = self.declare_parameter

        self.path_udp_port = int(p("path_udp_port", 5006).value)
        self.gui_host = str(p("gui_host", "10.31.59.183").value)
        self.gui_udp_port = int(p("gui_udp_port", 5005).value)
        # Miroir ROS host (go2_perception cmd_vel_udp) — 5005 = GUI Qt
        self.cmd_vel_udp_port = int(p("cmd_vel_udp_port", 5014).value)
        # pick_trigger status (odom / patrol_active)
        self.status_udp_port = int(p("status_udp_port", 5011).value)
        # Teleop PC (Jazzy) → UDP :5015 (DDS Foxy↔Jazzy cassé sur Twist)
        self.teleop_udp_port = int(p("teleop_udp_port", 5015).value)
        # Vitesse manuelle (télécommande Unitree) → SportModeState, sinon twist odom
        self.sport_state_topic = str(
            p("sport_state_topic", "/sportmodestate").value
        )
        self.mirror_motion_udp = bool(p("mirror_motion_udp", True).value)
        self.odom_topic = p("odom_topic", "/utlidar/robot_odom").value
        self.auto_stand = p("auto_stand", True).value
        rate_hz = float(p("rate_hz", 20.0).value)

        self.max_vx = float(p("max_vx", 0.6).value)
        self.max_vy = float(p("max_vy", 0.4).value)
        self.max_vz = float(p("max_vz", 0.8).value)
        self.cmd_timeout = float(p("cmd_timeout", 0.6).value)

        self.g_max_vx = float(p("goal_max_vx", 0.4).value)
        self.g_max_vy = float(p("goal_max_vy", 0.3).value)
        self.g_max_vz = float(p("goal_max_vz", 0.6).value)
        self.kp_lin = float(p("kp_lin", 1.0).value)
        self.kp_ang = float(p("kp_ang", 1.5).value)
        self.pos_tol = float(p("pos_tol", 0.15).value)
        self.yaw_tol = float(p("yaw_tol", 0.15).value)
        self.near_dist = float(p("near_dist", 0.35).value)
        self.turn_first = float(p("turn_first", 0.5).value)
        self.goal_timeout = float(p("goal_timeout", 90.0).value)
        self.odom_timeout = float(p("odom_timeout", 0.5).value)
        self.max_waypoint_dist = float(p("max_waypoint_dist", 20.0).value)
        self.start_at_nearest = bool(p("start_at_nearest", True).value)
        self.apply_waypoint_yaw = bool(p("apply_waypoint_yaw", False).value)
        self.ignore_frame_mismatch = bool(p("ignore_frame_mismatch", True).value)

        # Frein / évitement obstacles (base_link depuis go2_obstacles)
        self.obstacle_stop = bool(p("obstacle_stop", True).value)
        self.obst_stop_x = float(p("obstacle_stop_x", 1.20).value)
        # Legacy isotropic half-width (fallback) — préférer empreinte asymétrique
        self.obst_stop_y = float(p("obstacle_stop_y", 0.45).value)
        self.obst_x_min = float(p("obstacle_x_min", 0.25).value)
        # Empreinte robot (base_link) : boîte à gauche → 43 cm depuis le centre
        self.robot_half_left = float(p("robot_half_left", 0.43).value)
        self.robot_half_right = float(p("robot_half_right", 0.20).value)
        self.avoid_margin = float(p("avoid_margin", 0.12).value)
        # Demi-taille cellule grid go2_obstacles (0.25 m) pour estimer l’emprise
        self.obst_cell_half = float(p("obst_cell_half", 0.13).value)
        self.avoid_after_sec = float(p("avoid_after_sec", 10.0).value)
        self.avoid_back_sec = float(p("avoid_back_sec", 1.2).value)
        self.avoid_side_sec = float(p("avoid_side_sec", 1.8).value)  # fallback
        self.avoid_side_min_sec = float(p("avoid_side_min_sec", 0.7).value)
        self.avoid_side_max_sec = float(p("avoid_side_max_sec", 4.5).value)
        self.avoid_fwd_sec = float(p("avoid_fwd_sec", 1.5).value)
        self.avoid_vx = float(p("avoid_vx", 0.25).value)
        self.avoid_vy = float(p("avoid_vy", 0.28).value)
        # Une fois chaque côté, puis attendre sur place
        self.avoid_max_attempts = int(p("avoid_max_attempts", 2).value)

        self.pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.status_pub = self.create_publisher(String, "/go2/patrol_status", 10)
        self.path_vis_pub = self.create_publisher(Path, "/go2/patrol_path_active", 10)
        # TRANSIENT_LOCAL : approach_pick voit l'état même s'il démarre après
        _patrol_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.patrol_active_pub = self.create_publisher(
            Bool, "/go2/patrol_active", _patrol_qos
        )
        # UDP avant _set_patrol_active (sinon crash au boot)
        self._gui_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._patrol_active = None  # force 1er publish
        self._set_patrol_active(False)
        # Feedback seulement — /cmd_vel est réservé à teleop_keyboard (un seul publisher)
        self.cmd_vel_pub = self.create_publisher(Twist, "/go2/cmd_vel", 10)
        self._teleop_override = False

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(String, "/go2_cmd", self.on_go2_cmd, 10)
        self.create_subscription(Bool, "/go2/front_blocked", self.on_front_blocked, 10)
        self.create_subscription(PoseArray, "/go2/obstacles", self.on_obstacles, 10)
        # Pick en cours → freiner la patrouille sans perdre le path
        self.create_subscription(Bool, "/go2/pick_busy", self.on_pick_busy, 10)
        # Unitree bare-DDS odom is RELIABLE+volatile.
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, odom_qos)
        self._last_motion_udp = 0.0
        self._sport_cmd = (0.0, 0.0, 0.0)  # dernier SportModeState
        self._sport_cmd_time = 0.0
        if SportModeState is not None:
            self.create_subscription(
                SportModeState, self.sport_state_topic, self.on_sport_state, 10
            )
            self.get_logger().info(
                "mirror manuel : %s + odom.twist → UDP cmd_vel"
                % self.sport_state_topic
            )
        else:
            self.get_logger().warn(
                "unitree_go.SportModeState absent — mirror manuel via odom.twist"
            )

        self.vx = self.vy = self.vz = 0.0
        self.last_cmd_time = 0.0
        self.was_moving = False
        self.enabled = False

        self.sequence = []
        self.seq_idx = 0
        self.seq_deadline = None

        self.odom = None
        self.odom_time = 0.0
        self.odom_frame = ""
        # First odom sample = origin for the GUI stream (no GPS / no map TF).
        self._gui_odom0 = None  # (x, y, yaw)
        self._gui_last_send = 0.0

        # Waypoints: list of (x, y, yaw_or_None)
        self.waypoints = []
        self.wp_index = 0
        self.path_frame = ""
        self.path_seq = -1
        self.goal = None
        self.phase = None
        self.goal_start = 0.0

        self._front_blocked = False
        self._obstacles_bl = []  # [(x,y), ...] base_link
        self._paused_obst = False
        self._pause_since = None
        # avoid: None | "back" | "side" | "forward"
        self._avoid_phase = None
        self._avoid_until = 0.0
        self._avoid_side = 1.0  # +Y base = gauche
        self._avoid_side_dur = self.avoid_side_sec
        self._avoid_side_dist = 0.0
        self._avoid_attempts = 0
        self._stuck_wait = False  # 2 esquives ratées → attendre sans reboucler
        self._pick_busy = False
        self._pick_hold_logged = False
        self._estop_latched = False  # GUI estop → figé jusqu'à nouveau path / stand
        # Watchdog lien PC : plus de heartbeat/path UDP → estop couché
        self.pc_watchdog = bool(p("pc_watchdog", True).value)
        self.pc_watchdog_sec = float(p("pc_watchdog_sec", 3.0).value)
        self._pc_seen = False
        self._pc_last_udp = 0.0
        self.pick_udp_port = int(p("pick_udp_port", 5010).value)

        self._udp_lock = threading.Lock()
        self._udp_pending = None
        self._udp_stop = False
        self._udp_sock = None
        self._udp_thread = threading.Thread(target=self._udp_loop, name="path_udp")
        self._udp_thread.daemon = True
        self._udp_thread.start()
        self._teleop_lock = threading.Lock()
        self._teleop_pending = None
        self._teleop_sock = None
        self._teleop_thread = threading.Thread(
            target=self._teleop_udp_loop, name="teleop_udp"
        )
        self._teleop_thread.daemon = True
        self._teleop_thread.start()

        self.create_timer(1.0 / rate_hz, self.tick)

        self.get_logger().info(
            "UDP path :%d → sport Move ; odom %s → GUI %s:%d ; obst_stop=%s x<%.2f "
            "footprint L=%.2f R=%.2f margin=%.2f"
            % (
                self.path_udp_port,
                self.odom_topic,
                self.gui_host,
                self.gui_udp_port,
                self.obstacle_stop,
                self.obst_stop_x,
                self.robot_half_left,
                self.robot_half_right,
                self.avoid_margin,
            )
        )
        if self.auto_stand:
            self.start_stand_sequence()
        else:
            self.enabled = True
            self.get_logger().info("auto_stand off : Move autorisé tout de suite")

    # ------------------------------------------------------------------
    def send(self, api_name, params=None):
        msg = Request()
        msg.header.identity.id = int(time.time() * 1000)
        msg.header.identity.api_id = SPORT_API[api_name]
        msg.parameter = json.dumps(params) if params is not None else ""
        self.pub.publish(msg)

    def set_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info("[patrol] %s" % text)

    def _set_patrol_active(self, active):
        active = bool(active)
        if active == self._patrol_active:
            return
        self._patrol_active = active
        self.patrol_active_pub.publish(Bool(data=active))
        self.get_logger().info("patrol_active=%s" % active)
        # Miroir host pick_trigger (UDP :5011)
        sock = getattr(self, "_gui_tx", None)
        if sock is not None:
            try:
                payload = json.dumps(
                    {"type": "patrol_active", "active": active},
                    separators=(",", ":"),
                ).encode("utf-8")
                sock.sendto(payload, (self.gui_host, self.status_udp_port))
            except OSError:
                pass

    def start_stand_sequence(self):
        self._estop_latched = False
        self.clear_path("canceled")
        self.enabled = False
        self.was_moving = False
        self.sequence = [("recovery_stand", 3.0), ("balance_stand", 1.5)]
        self.seq_idx = 0
        self.seq_deadline = None
        self.get_logger().info("séquence mise debout…")

    def clear_path(self, status=None):
        had = bool(self.waypoints) or self.goal is not None
        self.waypoints = []
        self.wp_index = 0
        self.goal = None
        self.phase = None
        self._paused_obst = False
        self._pause_since = None
        self._avoid_phase = None
        self._avoid_attempts = 0
        self._stuck_wait = False
        self._set_patrol_active(False)
        if had and status:
            self.set_status(status)

    # ------------------------------------------------------------------
    def _send_gui_json(self, obj):
        try:
            payload = json.dumps(obj, separators=(",", ":"), allow_nan=False).encode(
                "utf-8"
            )
            self._gui_tx.sendto(payload, (self.gui_host, self.gui_udp_port))
        except (OSError, ValueError) as exc:
            self.get_logger().warning("UDP GUI: %s" % exc)

    def _emit_cmd_vel(self, vx, vy, vz, publish_ros=True):
        """Feedback /go2/cmd_vel + UDP PC (:5005 GUI + :5014). Jamais /cmd_vel."""
        vx, vy, vz = float(vx), float(vy), float(vz)
        if publish_ros:
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = vz
            self.cmd_vel_pub.publish(msg)
        payload = {"type": "cmd_vel", "vx": vx, "vy": vy, "vz": vz}
        self._send_gui_json(payload)
        try:
            raw = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode(
                "utf-8"
            )
            self._gui_tx.sendto(raw, (self.gui_host, self.cmd_vel_udp_port))
        except (OSError, ValueError):
            pass

    def _maybe_mirror_motion(self, vx, vy, vz):
        """Envoie la vitesse réelle (manuel / remote) quand on ne pilote pas le path."""
        if not self.mirror_motion_udp:
            return
        # Pendant patrouille / avoid / pick / teleop : tick envoie déjà la consigne
        if (
            self.goal is not None
            or self._pick_busy
            or self._avoid_phase is not None
            or self._teleop_override
        ):
            return
        now = time.monotonic()
        if now - self._last_motion_udp < 0.05:  # ~20 Hz
            return
        self._last_motion_udp = now
        self._emit_cmd_vel(vx, vy, vz, publish_ros=False)

    def on_sport_state(self, msg):
        # velocity[3] corps + yaw_speed — télécommande / app Unitree
        try:
            vx = float(msg.velocity[0])
            vy = float(msg.velocity[1])
            vz = float(msg.yaw_speed)
        except (AttributeError, IndexError, TypeError):
            return
        self._sport_cmd = (vx, vy, vz)
        self._sport_cmd_time = time.monotonic()

    def on_odom(self, msg):
        pos = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if yaw is None:
            return
        x, y = float(pos.x), float(pos.y)
        self.odom = (x, y, yaw)
        self.odom_time = time.monotonic()
        self.odom_frame = msg.header.frame_id

        # Manuel : privilégier odom.twist (fiable) ; si sport a une consigne plus
        # forte (remote), prendre le max en |·|.
        tw = msg.twist.twist
        ovx = float(tw.linear.x)
        ovy = float(tw.linear.y)
        ovz = float(tw.angular.z)
        vx, vy, vz = ovx, ovy, ovz
        if (time.monotonic() - self._sport_cmd_time) < 0.3:
            svx, svy, svz = self._sport_cmd
            if abs(svx) + abs(svy) + abs(svz) > abs(ovx) + abs(ovy) + abs(ovz):
                vx, vy, vz = svx, svy, svz
        self._maybe_mirror_motion(vx, vy, vz)

        # Stream pose relative to the first sample. The GUI anchors that to
        # wherever the dog was placed on the map (no GPS).
        now = self.odom_time
        if self._gui_odom0 is None:
            self._gui_odom0 = (x, y, yaw)
            self._send_gui_json({"type": "odom_pose", "x": 0.0, "y": 0.0, "theta": 0.0})
            self._gui_last_send = now
            return
        if now - self._gui_last_send < 0.05:  # ~20 Hz
            return
        x0, y0, yaw0 = self._gui_odom0
        dx, dy = x - x0, y - y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        xr = c * dx + s * dy
        yr = -s * dx + c * dy
        tr = wrap(yaw - yaw0)
        self._gui_last_send = now
        self._send_gui_json(
            {"type": "odom_pose", "x": float(xr), "y": float(yr), "theta": float(tr)}
        )

    def on_front_blocked(self, msg):
        # Conservé pour status / debug — ne bloque plus la patrouille seul
        # (trop large : freine les demi-tours même si le waypoint est libre).
        self._front_blocked = bool(msg.data)

    def on_pick_busy(self, msg):
        busy = bool(msg.data)
        if busy and not self._pick_busy:
            self._pick_hold_logged = False
        if not busy and self._pick_busy:
            self.set_status(
                "patrol_resume_after_pick wp=%d/%d"
                % (self.wp_index + 1, max(1, len(self.waypoints)))
            )
            self._pick_hold_logged = False
        self._pick_busy = busy

    def on_obstacles(self, msg):
        pts = []
        for pose in msg.poses:
            pts.append((float(pose.position.x), float(pose.position.y)))
        self._obstacles_bl = pts

    def _path_frame(self):
        """(ux, uy, stop_along) du segment robot→waypoint en base_link, ou None."""
        if self.odom is None or self.goal is None:
            return None
        x, y, yaw = self.odom
        gx, gy, _gyaw = self.goal
        dx, dy = gx - x, gy - y
        dist_goal = math.hypot(dx, dy)
        if dist_goal < 1e-3:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        gbx = c * dx + s * dy
        gby = -s * dx + c * dy
        inv = 1.0 / dist_goal
        ux, uy = gbx * inv, gby * inv
        stop_along = min(self.obst_stop_x, dist_goal)
        return ux, uy, stop_along

    def _lat_overlaps_footprint(self, lat):
        """Chevauchement obstacle (cellule) ↔ empreinte robot sur l’axe latéral path."""
        cell = self.obst_cell_half
        o_lo, o_hi = lat - cell, lat + cell
        r_lo = -self.robot_half_right
        r_hi = self.robot_half_left
        return o_lo <= r_hi and o_hi >= r_lo

    def path_obstacle_ahead(self):
        """Obstacle sur le segment robot → prochain waypoint (pas tout le +X robot).

        Pendant un demi-tour, le corps peut faire face à un mur sans que le
        waypoint soit bloqué : on ne freine que si un cluster est sur la trajectoire.
        Empreinte asymétrique (boîte gauche 43 cm).
        """
        if not self.obstacle_stop or not self._obstacles_bl:
            return False
        frame = self._path_frame()
        if frame is None:
            return False
        ux, uy, stop_along = frame

        for ox, oy in self._obstacles_bl:
            along = ox * ux + oy * uy
            if along < self.obst_x_min or along > stop_along:
                continue
            lat = ux * oy - uy * ox
            if self._lat_overlaps_footprint(lat):
                return True
        return False

    def _blocking_cluster_lat(self):
        """Emprise latérale des obstacles qui chevauchent (ou frôlent) l’empreinte."""
        frame = self._path_frame()
        if frame is None or not self._obstacles_bl:
            return None
        ux, uy, stop_along = frame
        lats = []
        # Uniquement le blob sur la trajectoire (+ petite marge), pas tout le couloir
        pad = max(self.robot_half_left, self.robot_half_right) + self.avoid_margin
        for ox, oy in self._obstacles_bl:
            along = ox * ux + oy * uy
            if along < self.obst_x_min or along > stop_along:
                continue
            lat = ux * oy - uy * ox
            if abs(lat) <= pad or self._lat_overlaps_footprint(lat):
                lats.append(lat)
        if not lats:
            return None
        return (min(lats), max(lats), sum(lats) / float(len(lats)))

    def _sidestep_distance(self, side, include_prev=True):
        """Distance latérale (m) perpendiculaire au path pour dégager l’obstacle.

        side > 0 → gauche du path (sens +lat) ; side < 0 → droite.
        """
        margin = self.avoid_margin
        cell = self.obst_cell_half
        cluster = self._blocking_cluster_lat()
        if cluster is None:
            return self.robot_half_left + self.robot_half_right + margin

        lat_min, lat_max, _ = cluster
        lat_min -= cell
        lat_max += cell

        if side > 0:
            # translation +lat : lat' = lat - D → lat_max - D <= -half_right - margin
            d = lat_max + self.robot_half_right + margin
        else:
            # translation -lat : lat' = lat + D → lat_min + D >= half_left + margin
            d = self.robot_half_left + margin - lat_min

        if include_prev and self._avoid_attempts >= 2 and self._avoid_side_dist > 0.0:
            d += self._avoid_side_dist

        return max(0.20, float(d))

    def _blocking_side_sign(self):
        """Choisit le côté qui demande le moins de décalage (boîte gauche → souvent droite)."""
        d_left = self._sidestep_distance(1.0, include_prev=False)
        d_right = self._sidestep_distance(-1.0, include_prev=False)
        # En cas d’égalité, préférer la droite (demi-largeur 0.20 vs 0.43)
        if d_right <= d_left:
            return -1.0
        return 1.0

    def _sidestep_duration(self, dist):
        vy = max(0.05, abs(self.avoid_vy))
        t = dist / vy
        return max(self.avoid_side_min_sec, min(self.avoid_side_max_sec, t))

    def _path_basis_cmd(self, v_along, v_lat):
        """(vx, vy) base_link pour vitesses along/lat du segment robot→waypoint."""
        frame = self._path_frame()
        if frame is None:
            # fallback : suppose path ≈ +X robot
            return (float(v_along), float(v_lat), 0.0)
        ux, uy, _ = frame
        # left (+lat) = (-uy, ux) dans base_link
        lx, ly = -uy, ux
        vx = v_along * ux + v_lat * lx
        vy = v_along * uy + v_lat * ly
        return (float(vx), float(vy), 0.0)

    def _start_avoidance(self, now):
        self._avoid_attempts += 1
        side = self._blocking_side_sign()
        if self._avoid_attempts % 2 == 0:
            side = -side
        self._avoid_side = side
        dist = self._sidestep_distance(side, include_prev=True)
        self._avoid_side_dist = dist
        self._avoid_side_dur = self._sidestep_duration(dist)
        self._avoid_phase = "back"
        self._avoid_until = now + self.avoid_back_sec
        self._paused_obst = False
        self._pause_since = None
        cluster = self._blocking_cluster_lat()
        span = (
            "%.2f..%.2f" % (cluster[0], cluster[1]) if cluster is not None else "?"
        )
        self.set_status(
            "avoid_start side=%s attempt=%d dist=%.2fm t=%.1fs span=%s"
            % (
                "left" if side > 0 else "right",
                self._avoid_attempts,
                dist,
                self._avoid_side_dur,
                span,
            )
        )

    def _retarget_nearest_waypoint_after(self):
        """Après esquive : viser le waypoint restant le plus proche (souvent après le blocage)."""
        if self.odom is None or not self.waypoints:
            return
        x, y, _ = self.odom
        # On a contourné : cherche d'abord parmi les wp suivants
        start = min(self.wp_index + 1, len(self.waypoints) - 1)
        best_i = start
        best_d = float("inf")
        for i in range(start, len(self.waypoints)):
            wx, wy, _ = self.waypoints[i]
            d = math.hypot(wx - x, wy - y)
            if d < best_d:
                best_d = d
                best_i = i
        # Si le wp courant est clairement plus proche, le garder
        if self.wp_index < len(self.waypoints):
            wx, wy, _ = self.waypoints[self.wp_index]
            d_cur = math.hypot(wx - x, wy - y)
            if d_cur + 0.4 < best_d:
                best_i = self.wp_index
                best_d = d_cur

        self.wp_index = best_i
        self.goal = None
        self.phase = None
        self._paused_obst = False
        self._pause_since = None
        self.set_status(
            "avoid_retarget wp=%d/%d dist=%.2f"
            % (best_i + 1, len(self.waypoints), best_d)
        )
        self._arm_current_waypoint()

    def _avoid_step(self, now):
        """Séquence : recul → sidestep → avance, dans le repère du path (pas ±Y robot)."""
        if self._avoid_phase is None:
            return None
        if now >= self._avoid_until:
            if self._avoid_phase == "back":
                self._avoid_phase = "side"
                side_t = self._avoid_side_dur
                self._avoid_until = now + side_t
                self.set_status(
                    "avoid_side dist=%.2fm t=%.1fs" % (self._avoid_side_dist, side_t)
                )
            elif self._avoid_phase == "side":
                # Si encore bloqué après le décalage : prolonger un peu le sidestep
                if self.path_obstacle_ahead() and self._avoid_side_dist < 2.5:
                    extra = min(1.2, self._sidestep_duration(0.35))
                    self._avoid_side_dist += 0.35
                    self._avoid_until = now + extra
                    self.set_status(
                        "avoid_side_extend +0.35m t=%.1fs" % extra
                    )
                else:
                    self._avoid_phase = "forward"
                    self._avoid_until = now + self.avoid_fwd_sec
                    self.set_status("avoid_forward")
            else:
                self._avoid_phase = None
                self._retarget_nearest_waypoint_after()
                return (0.0, 0.0, 0.0)

        side_v = self._avoid_side * self.avoid_vy
        if self._avoid_phase == "back":
            return self._path_basis_cmd(-self.avoid_vx, 0.0)
        if self._avoid_phase == "side":
            return self._path_basis_cmd(0.0, side_v)
        if self._avoid_phase == "forward":
            return self._path_basis_cmd(self.avoid_vx, side_v * 0.35)
        return (0.0, 0.0, 0.0)

    def _apply_teleop(self, vx, vy, vz, source="ros"):
        """Teleop prioritaire : pause la patrouille (sans effacer le path)."""
        self.vx = clamp(float(vx), self.max_vx)
        self.vy = clamp(float(vy), self.max_vy)
        self.vz = clamp(float(vz), self.max_vz)
        self.last_cmd_time = time.monotonic()
        if self._pick_busy:
            return
        # Override loco : une seule source Move = teleop
        if not self._teleop_override:
            self.get_logger().info("teleop override ON (%s) — patrouille en pause" % source)
        self._teleop_override = True
        if self._avoid_phase is not None:
            self._avoid_phase = None

    def on_cmd_vel(self, msg):
        self._apply_teleop(msg.linear.x, msg.linear.y, msg.angular.z, source="ros")

    def on_go2_cmd(self, msg):
        name = msg.data.strip().lower()
        if name in ("cancel", "cancel_goal", "cancel_path"):
            self.clear_path("canceled")
            return
        if name == "stand":
            self.start_stand_sequence()
            return
        if name not in SPORT_API or name == "move":
            self.get_logger().warn("commande inconnue : '%s'" % name)
            return
        self.clear_path("canceled")
        self.sequence = []
        self.seq_idx = 0
        self.seq_deadline = None
        self.was_moving = False
        self.enabled = name in KEEPS_MOVE_ENABLED
        self.send(name)
        state = "actif" if self.enabled else "désactivé"
        self.get_logger().info("commande '%s' envoyée. pilotage %s" % (name, state))

    def _udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", self.path_udp_port))
        except OSError as exc:
            self.get_logger().error(
                "bind UDP :%d impossible : %s" % (self.path_udp_port, exc)
            )
            sock.close()
            return
        sock.settimeout(0.5)
        self._udp_sock = sock
        self.get_logger().info("écoute UDP path 0.0.0.0:%d" % self.path_udp_port)
        while not self._udp_stop:
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                text = data.decode("utf-8")
                payload = json.loads(text)
            except (UnicodeDecodeError, ValueError) as exc:
                self.get_logger().warn("UDP path invalide de %s : %s" % (addr, exc))
                continue
            typ = str(payload.get("type") or "").lower()
            with self._udp_lock:
                # Watchdog armé seulement par heartbeat GUI (évite false estop
                # si l'ancien GUI n'envoie qu'un path une fois).
                if typ in ("heartbeat", "hb", "ping"):
                    self._pc_seen = True
                    self._pc_last_udp = time.monotonic()
                else:
                    # Tout paquet PC rafraîchit le timer si déjà armé
                    if self._pc_seen:
                        self._pc_last_udp = time.monotonic()
                    self._udp_pending = payload
            if typ not in ("heartbeat", "hb", "ping"):
                self.get_logger().info(
                    "UDP path reçu de %s (%d octets)" % (addr[0], len(data))
                )
        try:
            sock.close()
        except OSError:
            pass

    def _drain_udp_path(self):
        with self._udp_lock:
            data = self._udp_pending
            self._udp_pending = None
        if data is None:
            return
        typ = str(data.get("type") or "").lower()
        if typ in ("heartbeat", "hb", "ping"):
            return
        if typ in ("estop", "emergency_stop", "stop", "cancel"):
            self.emergency_stop(reason="estop")
            return
        self.load_path(data)

    def _notify_pick_estop(self):
        """Reset bras via approach_pick local (:5010)."""
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            payload = json.dumps(
                {"type": "estop"}, separators=(",", ":")
            ).encode("utf-8")
            sock.sendto(payload, ("127.0.0.1", self.pick_udp_port))
            sock.close()
        except OSError:
            pass

    def emergency_stop(self, reason="estop"):
        """GUI / UDP / link-loss : stop, couché (StandDown), reset bras, figé."""
        if self._estop_latched and reason != "estop":
            # déjà figé (ex. link_lost répété)
            return
        self._estop_latched = True
        self.clear_path("estop")
        self.enabled = False
        self._teleop_override = False
        self.vx = self.vy = self.vz = 0.0
        self._avoid_phase = None
        self._paused_obst = False
        try:
            self.send("stop_move")
        except Exception:
            pass
        self.was_moving = False
        self._emit_cmd_vel(0.0, 0.0, 0.0)
        # Couché comme en début de pick (StandDown), pas sit
        try:
            self.send("stand_down")
        except Exception:
            pass
        self._notify_pick_estop()
        self.set_status("estop" if reason == "estop" else "estop_%s" % reason)
        self.get_logger().warn(
            "ESTOP(%s) — path cleared, stand_down, pick reset, latched" % reason
        )

    def _poll_pc_watchdog(self, now):
        if not self.pc_watchdog or self._estop_latched:
            return
        if not self._pc_seen:
            return
        if self.pc_watchdog_sec <= 0.0:
            return
        age = now - self._pc_last_udp
        if age >= self.pc_watchdog_sec:
            self.get_logger().warn(
                "PC link lost (%.1fs sans UDP) → ESTOP stand_down" % age
            )
            self.emergency_stop(reason="link_lost")

    def _teleop_udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", self.teleop_udp_port))
        except OSError as exc:
            self.get_logger().error(
                "bind teleop UDP :%d : %s" % (self.teleop_udp_port, exc)
            )
            sock.close()
            return
        sock.settimeout(0.5)
        self._teleop_sock = sock
        self.get_logger().info(
            "écoute UDP teleop 0.0.0.0:%d (PC teleop_keyboard)" % self.teleop_udp_port
        )
        while not self._udp_stop:
            try:
                data, _addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            if not isinstance(payload, dict):
                continue
            if str(payload.get("type") or "").lower() not in ("cmd_vel", "teleop"):
                continue
            with self._teleop_lock:
                self._teleop_pending = payload
        try:
            sock.close()
        except OSError:
            pass

    def _drain_udp_teleop(self):
        with self._teleop_lock:
            data = self._teleop_pending
            self._teleop_pending = None
        if data is None:
            return
        try:
            self._apply_teleop(
                data.get("vx", 0.0),
                data.get("vy", 0.0),
                data.get("vz", 0.0),
                source="udp",
            )
        except (TypeError, ValueError):
            pass

    def load_path(self, data):
        if not isinstance(data, dict):
            self.get_logger().error("path JSON : objet attendu")
            return

        raw = data.get("poses") or []
        if len(raw) < 2:
            self.get_logger().warn("path trop court (%d poses)" % len(raw))
            return
        # Nouveau path = reprise après estop
        self._estop_latched = False

        frame = str(data.get("frame_id") or "map")
        seq = int(data.get("seq") or 0)
        relative = frame in ("robot_start", "base", "base_link") or bool(
            data.get("relative")
        )

        if relative:
            if self.odom is None:
                self.get_logger().error("path relatif refusé : pas d'odom")
                self.set_status("rejected_no_odom")
                return
            ox, oy, oyaw = self.odom
            c, s = math.cos(oyaw), math.sin(oyaw)
            wps = []
            for i, item in enumerate(raw):
                try:
                    xr = float(item["x"])
                    yr = float(item["y"])
                    thr = float(item.get("theta", 0.0))
                except (KeyError, TypeError, ValueError) as exc:
                    self.get_logger().error("pose %d invalide : %s" % (i, exc))
                    return
                gx = ox + c * xr - s * yr
                gy = oy + s * xr + c * yr
                gyaw = wrap(oyaw + thr) if self.apply_waypoint_yaw else None
                wps.append((gx, gy, gyaw))
            # Re-zero GUI stream so the map dog tracks this mission origin.
            self._gui_odom0 = (ox, oy, oyaw)
            self._send_gui_json(
                {"type": "odom_pose", "x": 0.0, "y": 0.0, "theta": 0.0}
            )
            self.wp_index = 0
            self.get_logger().info(
                "path relatif → odom origin (%.2f, %.2f, %.0f°)"
                % (ox, oy, math.degrees(oyaw))
            )
        else:
            if (
                self.odom_frame
                and frame
                and frame != self.odom_frame
                and not self.ignore_frame_mismatch
            ):
                self.get_logger().error(
                    "frame path '%s' != odom '%s'" % (frame, self.odom_frame)
                )
                self.set_status("rejected_frame")
                return
            wps = []
            for i, item in enumerate(raw):
                try:
                    x = float(item["x"])
                    y = float(item["y"])
                    theta = float(item.get("theta", 0.0))
                except (KeyError, TypeError, ValueError) as exc:
                    self.get_logger().error("pose %d invalide : %s" % (i, exc))
                    return
                yaw = theta if self.apply_waypoint_yaw else None
                wps.append((x, y, yaw))
            self.wp_index = self._pick_start_index(wps)

        self.path_frame = frame
        self.path_seq = seq
        self.waypoints = wps
        self.publish_path_vis(wps, "odom" if relative else frame)
        self._set_patrol_active(True)
        self.set_status(
            "path_loaded seq=%d poses=%d start=%d relative=%s"
            % (seq, len(wps), self.wp_index, relative)
        )
        self._arm_current_waypoint()

    def _pick_start_index(self, wps):
        if not self.start_at_nearest or self.odom is None:
            return 0
        x, y, _ = self.odom
        best_i, best_d = 0, float("inf")
        for i, (wx, wy, _) in enumerate(wps):
            d = math.hypot(wx - x, wy - y)
            if d < best_d:
                best_d, best_i = d, i
        return best_i

    def publish_path_vis(self, wps, frame):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = frame or "map"
        for x, y, yaw in wps:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            if yaw is None:
                ps.pose.orientation.w = 1.0
            else:
                qx, qy, qz, qw = yaw_to_quat(yaw)
                ps.pose.orientation.x = qx
                ps.pose.orientation.y = qy
                ps.pose.orientation.z = qz
                ps.pose.orientation.w = qw
            path.poses.append(ps)
        self.path_vis_pub.publish(path)

    def _arm_current_waypoint(self):
        if self.wp_index >= len(self.waypoints):
            self.goal = None
            self.phase = None
            self.waypoints = []
            self._set_patrol_active(False)
            self.set_status("path_done")
            return
        if not self.enabled:
            self.get_logger().warn("path en attente : robot pas prêt")
            return
        now = time.monotonic()
        if not self.odom_is_fresh(now):
            self.get_logger().warn("path en attente : pas d'odom fraîche")
            return

        gx, gy, gyaw = self.waypoints[self.wp_index]
        x, y, _ = self.odom
        dist = math.hypot(gx - x, gy - y)
        if dist > self.max_waypoint_dist:
            self.get_logger().warn(
                "waypoint %d à %.1f m > max_waypoint_dist %.1f — path annulé"
                % (self.wp_index, dist, self.max_waypoint_dist)
            )
            self.clear_path("rejected_far")
            return

        self.goal = (gx, gy, gyaw)
        self.phase = "drive"
        self.goal_start = now
        self.set_status(
            "driving wp=%d/%d dist=%.2f"
            % (self.wp_index + 1, len(self.waypoints), dist)
        )

    def odom_is_fresh(self, now):
        return self.odom is not None and (now - self.odom_time) < self.odom_timeout

    # ------------------------------------------------------------------
    def goal_step(self, now):
        zero = (0.0, 0.0, 0.0)
        if not self.odom_is_fresh(now):
            self.get_logger().warn("odom perdue : arrêt")
            self.clear_path("odom_lost")
            return zero
        if now - self.goal_start > self.goal_timeout:
            self.set_status("timeout wp=%d" % self.wp_index)
            self.goal = None
            self.phase = None
            # skip to next
            self.wp_index += 1
            self._arm_current_waypoint()
            return zero

        x, y, yaw = self.odom
        gx, gy, gyaw = self.goal
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)

        if self.phase == "drive" and dist <= self.pos_tol:
            self.phase = "align"

        if self.phase == "drive":
            if dist > self.near_dist:
                heading_err = wrap(math.atan2(dy, dx) - yaw)
                vz = clamp(self.kp_ang * heading_err, self.g_max_vz)
                if abs(heading_err) > self.turn_first:
                    return (0.0, 0.0, vz)
                vx = min(self.kp_lin * dist, self.g_max_vx)
                return (vx, 0.0, vz)
            c, s = math.cos(yaw), math.sin(yaw)
            ex = c * dx + s * dy
            ey = -s * dx + c * dy
            vx = clamp(self.kp_lin * ex, self.g_max_vx)
            vy = clamp(self.kp_lin * ey, self.g_max_vy)
            vz = 0.0
            if gyaw is not None:
                vz = clamp(self.kp_ang * wrap(gyaw - yaw), self.g_max_vz)
            return (vx, vy, vz)

        if gyaw is None:
            self._waypoint_reached()
            return zero
        yaw_err = wrap(gyaw - yaw)
        if abs(yaw_err) <= self.yaw_tol:
            self._waypoint_reached()
            return zero
        return (0.0, 0.0, clamp(self.kp_ang * yaw_err, self.g_max_vz))

    def _waypoint_reached(self):
        self.get_logger().info(
            "waypoint %d/%d atteint" % (self.wp_index + 1, len(self.waypoints))
        )
        self.goal = None
        self.phase = None
        self.wp_index += 1
        self._arm_current_waypoint()

    # ------------------------------------------------------------------
    def tick(self):
        self._drain_udp_path()
        self._drain_udp_teleop()
        now = time.monotonic()
        self._poll_pc_watchdog(now)

        # ESTOP latched : zéro Move, ignore teleop / path résiduel
        if self._estop_latched:
            if self.was_moving:
                try:
                    self.send("stop_move")
                except Exception:
                    pass
                self.was_moving = False
            self._emit_cmd_vel(0.0, 0.0, 0.0)
            self._teleop_override = False
            self.vx = self.vy = self.vz = 0.0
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
                    self.enabled = True
                    self.get_logger().info("robot prêt")
                    if self.waypoints and self.goal is None:
                        self._arm_current_waypoint()
            return

        if not self.enabled:
            return

        # Path arrived while standing up: arm when ready.
        if self.waypoints and self.goal is None and self.wp_index < len(self.waypoints):
            self._arm_current_waypoint()

        # Pick / approach / séquence bras : laisser la main, garder le path
        if self._pick_busy:
            if self.was_moving:
                self.send("stop_move")
                self.was_moving = False
            self._emit_cmd_vel(0.0, 0.0, 0.0)
            if self._avoid_phase is not None:
                self._avoid_phase = None
            if not self._pick_hold_logged:
                self._pick_hold_logged = True
                self.set_status("patrol_hold_for_pick")
            if self.goal is not None:
                self.goal_start = now  # ne pas timeout pendant le pick
            return

        # Teleop (clavier / UDP) : une seule consigne Move, patrouille en pause
        if self._teleop_override:
            fresh = (now - self.last_cmd_time) < self.cmd_timeout
            if fresh:
                if self.goal is not None:
                    self.goal_start = now  # pas de timeout wp pendant teleop
                vx, vy, vz = self.vx, self.vy, self.vz
                moving = any(abs(v) > 1e-3 for v in (vx, vy, vz))
                self._emit_cmd_vel(vx, vy, vz)
                if moving:
                    self.send("move", {"x": float(vx), "y": float(vy), "z": float(vz)})
                    self.was_moving = True
                elif self.was_moving:
                    self.send("stop_move")
                    self.was_moving = False
                return
            # timeout teleop → reprise patrouille
            self._teleop_override = False
            self.vx = self.vy = self.vz = 0.0
            self.get_logger().info("teleop override OFF — reprise patrouille")
            if self.waypoints and self.goal is None and self.wp_index < len(self.waypoints):
                self._arm_current_waypoint()

        # Évitement en cours (ne pas interrompre par le frein)
        if self._avoid_phase is not None and self.goal is not None:
            cmd = self._avoid_step(now)
            if cmd is not None:
                vx, vy, vz = cmd
                moving = any(abs(v) > 1e-3 for v in (vx, vy, vz))
                self._emit_cmd_vel(vx, vy, vz)
                if moving:
                    self.send("move", {"x": float(vx), "y": float(vy), "z": float(vz)})
                    self.was_moving = True
                elif self.was_moving:
                    self.send("stop_move")
                    self.was_moving = False
                self.goal_start = now
                return

        # Obstacle sur le path → stop ; après avoid_after_sec → esquive (max 2×)
        if self.goal is not None and self.path_obstacle_ahead():
            if self.was_moving:
                self.send("stop_move")
                self.was_moving = False
            self._emit_cmd_vel(0.0, 0.0, 0.0)

            if self._stuck_wait:
                # Déjà essayé les 2 côtés : rester ici jusqu'à libération
                self.goal_start = now
                return

            if not self._paused_obst:
                self._paused_obst = True
                self._pause_since = now
                self.set_status("paused_obstacle")
            elif (
                self._pause_since is not None
                and (now - self._pause_since) >= self.avoid_after_sec
            ):
                if self._avoid_attempts >= self.avoid_max_attempts:
                    self._stuck_wait = True
                    self._paused_obst = True
                    self.set_status(
                        "stuck_wait (2 esquives) — attente sur place"
                    )
                else:
                    self._start_avoidance(now)
            self.goal_start = now
            return

        # Chemin libre à nouveau
        if self._stuck_wait or self._paused_obst:
            was_stuck = self._stuck_wait
            self._stuck_wait = False
            self._paused_obst = False
            self._pause_since = None
            self._avoid_attempts = 0
            if self.goal is not None:
                self.set_status(
                    "%s wp=%d/%d"
                    % (
                        "resume_after_stuck" if was_stuck else "resume_after_obstacle",
                        self.wp_index + 1,
                        len(self.waypoints),
                    )
                )
                self.goal_start = now

        if self.goal is not None:
            vx, vy, vz = self.goal_step(now)
        else:
            fresh = (now - self.last_cmd_time) < self.cmd_timeout
            vx, vy, vz = (self.vx, self.vy, self.vz) if fresh else (0.0, 0.0, 0.0)

        moving = any(abs(v) > 1e-3 for v in (vx, vy, vz))
        self._emit_cmd_vel(vx, vy, vz)
        if moving:
            self.send("move", {"x": float(vx), "y": float(vy), "z": float(vz)})
            self.was_moving = True
        elif self.was_moving:
            self.send("stop_move")
            self.was_moving = False


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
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
        if getattr(node, "_teleop_sock", None) is not None:
            try:
                node._teleop_sock.close()
            except OSError:
                pass
        try:
            node._gui_tx.close()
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
