#!/usr/bin/env python3
"""
Pont ROS 2 Foxy pour Unitree Go2 :
  - teleop_twist_keyboard (/cmd_vel) -> API sport
  - navigation simple vers un but, a partir de /utlidar/robot_odom

Lancement :
    python3 go2_teleop_bridge.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard      # autre terminal

Buts (PoseStamped) :
    # absolu (repere de l'odometrie), cap final 90 deg :
    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
      "{header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.5}, \
        orientation: {x: 0.0, y: 0.0, z: 0.7071, w: 0.7071}}}"
    # position seule (quaternion nulle = pas de cap impose) :
    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
      "{pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 0.0}}}"
    # relatif au robot : 1 m devant
    ros2 topic pub --once /goal_rel geometry_msgs/msg/PoseStamped \
      "{pose: {position: {x: 1.0}, orientation: {w: 0.0}}}"
    # annuler
    ros2 topic pub --once /go2_cmd std_msgs/msg/String "{data: 'cancel'}"

Etat du but : ros2 topic echo /go2_goal_status

Commandes manuelles (/go2_cmd, std_msgs/String) :
    stand, sit, stand_down, stand_up, balance_stand, recovery_stand,
    rise_sit, stop_move, damp, cancel,
    sit, rise_sit     # baisser / remonter (Go2 n'a pas BodyHeight)

Priorites : une commande /cmd_vel NON NULLE (touche de mouvement) annule le but.
Les Twist nuls n'annulent rien (teleop_twist_keyboard en publie regulierement).

ATTENTION : aucun evitement d'obstacles. Vitesses plafonnees, timeout du but,
arret si l'odometrie disparait. A tester avec de la place et la telecommande
a portee.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

# L'emplacement du message Request depend de votre installation du SDK.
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

# Commandes apres lesquelles Move reste autorise.
KEEPS_MOVE_ENABLED = {"balance_stand", "recovery_stand", "stop_move", "rise_sit"}


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q):
    """Yaw d'une quaternion, ou None si la quaternion est nulle (invalide)."""
    norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if norm < 1e-9:
        return None
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Go2TeleopBridge(Node):
    def __init__(self):
        super().__init__("go2_teleop_bridge")
        p = self.declare_parameter

        # Teleop
        self.max_vx = p("max_vx", 0.6).value          # m/s
        self.max_vy = p("max_vy", 0.4).value          # m/s
        self.max_vz = p("max_vz", 0.8).value          # rad/s
        self.cmd_timeout = p("cmd_timeout", 0.6).value
        self.auto_stand = p("auto_stand", True).value
        rate_hz = p("rate_hz", 20.0).value

        # Navigation vers un but
        self.odom_topic = p("odom_topic", "/utlidar/robot_odom").value
        self.g_max_vx = p("goal_max_vx", 0.4).value
        self.g_max_vy = p("goal_max_vy", 0.3).value
        self.g_max_vz = p("goal_max_vz", 0.6).value
        self.kp_lin = p("kp_lin", 1.0).value
        self.kp_ang = p("kp_ang", 1.5).value
        self.pos_tol = p("pos_tol", 0.10).value        # m
        self.yaw_tol = p("yaw_tol", 0.10).value        # rad
        self.near_dist = p("near_dist", 0.35).value    # m : correction fine
        self.turn_first = p("turn_first", 0.5).value   # rad : tourne sur place
        self.goal_timeout = p("goal_timeout", 60.0).value   # s
        self.odom_timeout = p("odom_timeout", 0.5).value    # s
        self.max_goal_dist = p("max_goal_dist", 5.0).value  # m

        self.pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.status_pub = self.create_publisher(String, "/go2_goal_status", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(String, "/go2_cmd", self.on_go2_cmd, 10)
        # QoS "best effort" : compatible avec un editeur fiable ou non.
        self.create_subscription(Odometry, self.odom_topic, self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_pose, 10)
        self.create_subscription(PoseStamped, "/goal_rel", self.on_goal_rel, 10)

        # Teleop
        self.vx = self.vy = self.vz = 0.0
        self.last_cmd_time = 0.0
        self.was_moving = False
        self.enabled = False

        # Sequence de mise debout
        self.sequence = []
        self.seq_idx = 0
        self.seq_deadline = None

        # Odometrie et but
        self.odom = None            # (x, y, yaw)
        self.odom_time = 0.0
        self.odom_frame = ""
        self.goal = None            # (x, y, yaw ou None)
        self.phase = None           # "drive" ou "align"
        self.goal_start = 0.0

        self.create_timer(1.0 / rate_hz, self.tick)

        if self.auto_stand:
            self.start_stand_sequence()
        else:
            self.enabled = True
            self.get_logger().info("auto_stand desactive : Move autorise immediatement.")

    # ------------------------------------------------------------------
    def send(self, api_name, params=None):
        msg = Request()
        msg.header.identity.id = int(time.time() * 1000)
        msg.header.identity.api_id = SPORT_API[api_name]
        msg.parameter = json.dumps(params) if params is not None else ""
        self.pub.publish(msg)

    def start_stand_sequence(self):
        """RecoveryStand puis BalanceStand, chacun envoye UNE seule fois."""
        self.finish_goal("canceled")
        self.enabled = False
        self.was_moving = False
        self.sequence = [("recovery_stand", 3.0), ("balance_stand", 1.5)]
        self.seq_idx = 0
        self.seq_deadline = None
        self.get_logger().info("Sequence de mise debout lancee...")

    # ------------------------------------------------------------------
    # But : gestion
    def set_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f"[but] {text}")

    def finish_goal(self, status):
        if self.goal is None:
            return
        self.goal = None
        self.phase = None
        self.set_status(status)

    def odom_is_fresh(self, now):
        return self.odom is not None and (now - self.odom_time) < self.odom_timeout

    def set_goal(self, gx, gy, gyaw):
        now = time.monotonic()
        if not self.enabled:
            self.get_logger().warn("But refuse : robot pas pret (pas debout / pilotage desactive).")
            self.set_status("rejected")
            return
        if not self.odom_is_fresh(now):
            self.get_logger().warn(f"But refuse : pas d'odometrie recente sur {self.odom_topic}.")
            self.set_status("rejected")
            return
        x, y, _ = self.odom
        dist = math.hypot(gx - x, gy - y)
        if dist > self.max_goal_dist:
            self.get_logger().warn(
                f"But refuse : a {dist:.1f} m (max_goal_dist = {self.max_goal_dist:.1f} m).")
            self.set_status("rejected")
            return

        self.goal = (gx, gy, gyaw)
        self.phase = "drive"
        self.goal_start = now
        yaw_txt = "sans cap impose" if gyaw is None else f"cap {math.degrees(gyaw):.0f} deg"
        self.get_logger().info(f"But recu : x={gx:.2f} y={gy:.2f} ({yaw_txt}), distance {dist:.2f} m.")
        self.set_status("driving")

    # ------------------------------------------------------------------
    # Callbacks
    def on_odom(self, msg):
        pos = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if yaw is None:
            return
        self.odom = (pos.x, pos.y, yaw)
        self.odom_time = time.monotonic()
        self.odom_frame = msg.header.frame_id

    def on_goal_pose(self, msg):
        frame = msg.header.frame_id
        if frame and self.odom_frame and frame != self.odom_frame:
            self.get_logger().warn(
                f"Repere du but '{frame}' != repere odometrie '{self.odom_frame}' : "
                "interprete comme etant dans le repere de l'odometrie (pas de TF).")
        pos = msg.pose.position
        self.set_goal(pos.x, pos.y, quat_to_yaw(msg.pose.orientation))

    def on_goal_rel(self, msg):
        if self.odom is None:
            self.get_logger().warn("But relatif refuse : pas d'odometrie recue.")
            self.set_status("rejected")
            return
        x, y, yaw = self.odom
        rx, ry = msg.pose.position.x, msg.pose.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        gx = x + c * rx - s * ry
        gy = y + s * rx + c * ry
        ryaw = quat_to_yaw(msg.pose.orientation)
        gyaw = None if ryaw is None else wrap(yaw + ryaw)
        self.set_goal(gx, gy, gyaw)

    def on_cmd_vel(self, msg):
        self.vx = clamp(msg.linear.x, self.max_vx)
        self.vy = clamp(msg.linear.y, self.max_vy)
        self.vz = clamp(msg.angular.z, self.max_vz)
        self.last_cmd_time = time.monotonic()
        # Une commande non nulle = l'operateur reprend la main.
        if self.goal is not None and any(abs(v) > 1e-3 for v in (self.vx, self.vy, self.vz)):
            self.finish_goal("canceled (teleop)")

    def on_go2_cmd(self, msg):
        raw = msg.data.strip().lower()
        parts = raw.split()
        name = parts[0] if parts else ""

        if name in ("cancel", "cancel_goal"):
            self.finish_goal("canceled")
            return
        if name == "stand":
            self.start_stand_sequence()
            return
        if name == "body_height":
            # API 1013 = A2 only ; Go2 répond 3203.
            self.get_logger().warn(
                "body_height non supporté sur Go2 — utilise 'sit' / 'rise_sit'"
            )
            return
        if name not in SPORT_API or name == "move":
            self.get_logger().warn(f"Commande inconnue : '{name}'")
            return

        # Commande unique : on interrompt sequence et but en cours.
        self.finish_goal("canceled")
        self.sequence = []
        self.seq_idx = 0
        self.seq_deadline = None
        self.was_moving = False
        self.enabled = name in KEEPS_MOVE_ENABLED
        self.send(name)
        state = "actif" if self.enabled else "desactive (envoyez 'stand' pour reprendre)"
        self.get_logger().info(f"Commande '{name}' envoyee. Pilotage /cmd_vel {state}.")

    # ------------------------------------------------------------------
    # Regulateur de but : retourne (vx, vy, vz)
    def goal_step(self, now):
        zero = (0.0, 0.0, 0.0)

        if not self.odom_is_fresh(now):
            self.get_logger().warn("Odometrie perdue : arret.")
            self.finish_goal("odom_lost")
            return zero
        if now - self.goal_start > self.goal_timeout:
            self.finish_goal("timeout")
            return zero

        x, y, yaw = self.odom
        gx, gy, gyaw = self.goal
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)

        if self.phase == "drive" and dist <= self.pos_tol:
            self.phase = "align"

        if self.phase == "drive":
            if dist > self.near_dist:
                # Loin : on s'oriente vers le but puis on avance.
                heading_err = wrap(math.atan2(dy, dx) - yaw)
                vz = clamp(self.kp_ang * heading_err, self.g_max_vz)
                if abs(heading_err) > self.turn_first:
                    return (0.0, 0.0, vz)
                vx = min(self.kp_lin * dist, self.g_max_vx)
                return (vx, 0.0, vz)
            # Pres : correction fine dans le repere du robot.
            c, s = math.cos(yaw), math.sin(yaw)
            ex = c * dx + s * dy
            ey = -s * dx + c * dy
            vx = clamp(self.kp_lin * ex, self.g_max_vx)
            vy = clamp(self.kp_lin * ey, self.g_max_vy)
            vz = 0.0
            if gyaw is not None:
                vz = clamp(self.kp_ang * wrap(gyaw - yaw), self.g_max_vz)
            return (vx, vy, vz)

        # Phase "align" : on tourne sur place jusqu'au cap demande.
        if gyaw is None:
            self.finish_goal("reached")
            return zero
        yaw_err = wrap(gyaw - yaw)
        if abs(yaw_err) <= self.yaw_tol:
            self.finish_goal("reached")
            return zero
        return (0.0, 0.0, clamp(self.kp_ang * yaw_err, self.g_max_vz))

    # ------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()

        # Phase de mise debout (commandes d'etat envoyees une fois chacune).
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
                    self.get_logger().info("Robot pret : pilotage actif.")
            return

        if not self.enabled:
            self.finish_goal("canceled")
            return

        if self.goal is not None:
            vx, vy, vz = self.goal_step(now)
        else:
            # Watchdog teleop : sans commande recente, vitesse nulle.
            fresh = (now - self.last_cmd_time) < self.cmd_timeout
            vx, vy, vz = (self.vx, self.vy, self.vz) if fresh else (0.0, 0.0, 0.0)

        moving = any(abs(v) > 1e-3 for v in (vx, vy, vz))
        if moving:
            self.send("move", {"x": float(vx), "y": float(vy), "z": float(vz)})
            self.was_moving = True
        elif self.was_moving:
            self.send("stop_move")
            self.was_moving = False


def main(args=None):
    rclpy.init(args=args)
    node = Go2TeleopBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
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