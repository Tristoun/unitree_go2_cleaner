#!/usr/bin/env python3
"""Séquence D1 v2 — simple :

  StandDown → descendre (pince ouverte) → attendre → pincer → remonter bras → RecoveryStand

Pas d'aller-retour. Bras reste en couple à la fin (pas de release).

Usage :
  python3 ~/pfe_ws/src/arm/d1_sequence_v2.py
  python3 ~/pfe_ws/src/arm/d1_sequence_v2.py --no-lie
"""

import argparse
import json
import math
import socket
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
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger

try:
    from unitree_api.msg import Request
except ImportError:
    from unitree_go.msg import Request

# Clustering pick (même ws) — fallback si package non sourcé
try:
    from go2_obstacles.pick_cluster import detect_pick_object, j0_from_base_xy
    from go2_obstacles.obstacle_node import _unpack_xyz, _yaw_rot
except ImportError:
    detect_pick_object = None
    j0_from_base_xy = None
    _unpack_xyz = None
    _yaw_rot = None


MIN_ANGLE = [-135.0, -90.0, -90.0, -135.0, -90.0, -135.0, -20.0]
MAX_ANGLE = [135.0, 90.0, 90.0, 135.0, 90.0, 135.0, 50.0]

TOLERANCE = 10.0
POSE_SETTLE = 2.2
WAIT_BEFORE_GRIP = 1.5
# Gros saut (HOME J1≈-87 → bas1 J1=90) : découper sinon le bras reste figé puis timeout.
MOVE_MAX_STEP = 40.0

GRIPPER_OPEN = 50.0  # butée firmware max (d1_cli / bridge)
GRIPPER_CLOSE = -20.0  # butée soft min J6
GRIPPER_REACH_TOL = 5.0
GRIPPER_STALL_EPS = 1.5
GRIPPER_STALL_NEEDED = 2
GRIPPER_MIN_PROGRESS = 8.0
GRIPPER_SQUEEZE = 8.0
GRIPPER_OPEN_TRIES = 6

SPORT_STAND_DOWN = 1005
SPORT_RECOVERY_STAND = 1006
SPORT_BALANCE_STAND = 1002

# Descente 2 étapes (feedback live) puis fermeture pince.
# J0 step1=901.0 → 90.1 (typo log). J1≈90.9 → clampé 90 butée soft.
BAS1 = [90.1, 90.0, -89.5, 13.0, 68.4, 3.8]
BAS2 = [90.0, 90.0, -49.6, 13.0, 67.9, 3.8]
GRAB = BAS2
# Pose repliée / départ (feedback J2≈91.8 — clampé à 90 butée logicielle).
HOME = [0.6, -87.4, 90.0, 3.1, 11.9, -5.6, 17.0]
POSES = {
    "bas1": BAS1 + [GRIPPER_OPEN],
    "bas_ouvert": BAS2 + [GRIPPER_OPEN],
    "home": list(HOME),
}
# Remontée = 1 seule consigne J1 (pas 40→36→35 : ça faisait des à-coups / allers-retours).
REMONTE_J1 = 35.0

# Après RecoveryStand : déposer sur le côté (J0 négatif = côté opposé au grab).
# Transit AU-DESSUS du panier (pas devant à hauteur rim), puis plongée PLACE2.
# J1↓ = plus haut ; J2↑ = plus haut. PLACE_OVER doit être plus haut que PLACE2.
PLACE_OVER_J1 = -13.4  # transit 7→8b (au-dessus panier)
PLACE_OVER_J2 = -14.7  # transit 7→8b
PLACE_PRE_J1 = PLACE_OVER_J1  # alias (anciens appels / logs)
# step1 = tourner J0 en hauteur ; step2 = plongée dépôt.
PLACE_J0 = -100.0
PLACE2 = [-100.0, 18.0, 22.6, 12.6, 50.4, -18.1, -17.0]
# Avant reset HOME : lever l’épaule pour ne pas cogner le Hesai.
RESET_J1_CLEAR = -5.0
POSES["place2"] = list(PLACE2)

# Lidar pick (accroupi) — extrinsics Hesai ≈ robot.launch / obstacle_node
LIDAR_X, LIDAR_Y, LIDAR_Z = 0.10, 0.0, 0.22
LIDAR_YAW = 1.57079632679
LIDAR_RANGE_MIN = 0.35
ARM_BASE_X, ARM_BASE_Y = 0.0, 0.0
# Hesai voit le sac ~J0 atan2≈68° ; grab réel demande plus loin
J0_OFFSET_DEG = 25.0
# Plancher bas : ne doit pas écraser atan2+offset (sinon tout finit à 90)
J0_MIN_RIGHT = 75.0
LIDAR_PICK_TIMEOUT = 3.0
ENABLE_LIDAR_PICK = True
# Miroir UDP pick → PC (même ports que go2_obstacles)
PICK_UDP_HOST = "192.168.23.74"
PICK_UDP_PORT = 5012
PICK_UDP_PORT_UI = 5013


def validate_pose(name, pose):
    if len(pose) != 7:
        raise ValueError("pose '%s' : 7 angles requis" % name)
    for i, angle in enumerate(pose):
        if angle < MIN_ANGLE[i] or angle > MAX_ANGLE[i]:
            raise ValueError(
                "POSE INVALIDE %s : J%d=%.1f hors [%.1f, %.1f]"
                % (name, i, angle, MIN_ANGLE[i], MAX_ANGLE[i])
            )


def clamp_angle(i, deg):
    return max(MIN_ANGLE[i], min(MAX_ANGLE[i], float(deg)))


def angle_sane(i, deg):
    return math.isfinite(deg) and MIN_ANGLE[i] - 1.0 <= deg <= MAX_ANGLE[i] + 1.0


class BrasSequenceV2(Node):
    def __init__(self):
        super().__init__("bras_sequence_v2")
        self.publisher = self.create_publisher(
            Float64MultiArray, "/d1/cmd_degrees", 10
        )
        self.joint_publisher = self.create_publisher(
            Float64MultiArray, "/d1/cmd_joint", 10
        )
        self.sport_pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.power_cli = self.create_client(SetBool, "/d1/power")
        self.enable_cli = self.create_client(SetBool, "/d1/enable")
        self.current_angles = None
        self._raw_angles = None
        self.j6_ok = True
        self._powered = False
        self._last_enable = 0.0
        self.gripper_hold_deg = None
        self._lidar_cloud = None
        self._lidar_pick = None  # (x,y,z,n) | None
        cloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            PointCloud2, "/lidar_points", self._on_lidar_cloud, cloud_qos
        )
        self._pick_scan_cli = self.create_client(Trigger, "/go2/lidar_pick_scan")
        self.create_subscription(
            Float64MultiArray,
            "/d1/joint_degrees",
            self._on_fb,
            qos_profile_sensor_data,
        )

    def _on_fb(self, msg):
        if len(msg.data) != 7:
            return
        raw = [float(x) for x in msg.data]
        self._raw_angles = raw
        self.current_angles = [
            clamp_angle(i, a) if not angle_sane(i, a) else a
            for i, a in enumerate(raw)
        ]
        self.j6_ok = angle_sane(6, raw[6])

    def _call_bool(self, cli, value, label, timeout=3.0):
        if not cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("Service %s absent" % label)
        req = SetBool.Request()
        req.data = bool(value)
        fut = cli.call_async(req)
        t0 = time.time()
        while rclpy.ok() and not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not fut.done():
            raise RuntimeError("%s timeout" % label)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError("%s échoué : %s" % (label, res))
        return res.message

    def wait_connected(self, timeout=8.0):
        print("Connexion bridge D1...")
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.current_angles is not None
                and self.publisher.get_subscription_count() >= 1
                and self.joint_publisher.get_subscription_count() >= 1
            ):
                break
        else:
            raise RuntimeError(
                "Bridge D1 injoignable — ros2 launch d1_arm d1.launch.py"
            )
        print("Power ON...")
        print(" ", self._call_bool(self.power_cli, True, "/d1/power"))
        self._powered = True
        time.sleep(0.3)
        print("Enable couple...")
        print(" ", self._call_bool(self.enable_cli, True, "/d1/enable"))
        self._last_enable = time.time()
        print(
            "Bridge OK · "
            + " ".join("%6.1f" % x for x in self.current_angles)
        )

    def ensure_enable(self, force=False):
        now = time.time()
        if not force and now - self._last_enable < 10.0:
            return
        try:
            if not self._powered:
                self._call_bool(self.power_cli, True, "/d1/power")
                self._powered = True
            self._call_bool(self.enable_cli, True, "/d1/enable")
            self._last_enable = time.time()
        except RuntimeError as exc:
            print("  warn ensure_enable:", exc)
            self._last_enable = time.time()

    def sport(self, api_id, params=None):
        t0 = time.time()
        while (
            self.sport_pub.get_subscription_count() < 1
            and time.time() - t0 < 3.0
            and rclpy.ok()
        ):
            rclpy.spin_once(self, timeout_sec=0.1)
        msg = Request()
        msg.header.identity.id = int(time.time() * 1000)
        msg.header.identity.api_id = int(api_id)
        msg.parameter = json.dumps(params) if params is not None else ""
        self.sport_pub.publish(msg)
        time.sleep(0.05)
        self.sport_pub.publish(msg)

    def go2_lie_down(self):
        print("Go2 → StandDown")
        self.sport(SPORT_STAND_DOWN)
        time.sleep(4.0)

    def go2_stand_up(self):
        print("Go2 → RecoveryStand")
        self.sport(SPORT_RECOVERY_STAND)
        time.sleep(4.0)
        self.sport(SPORT_BALANCE_STAND)
        time.sleep(1.0)

    def _on_lidar_cloud(self, msg):
        self._lidar_cloud = msg

    def _cloud_to_base_points(self, msg):
        if _unpack_xyz is None or _yaw_rot is None:
            return []
        pts = []
        for x, y, z in _unpack_xyz(msg, stride_pts=2):
            r = math.sqrt(x * x + y * y + z * z)
            if r < LIDAR_RANGE_MIN or r > 8.0:
                continue
            xr, yr, zr = _yaw_rot(x, y, z, LIDAR_YAW)
            pts.append((xr + LIDAR_X, yr + LIDAR_Y, zr + LIDAR_Z))
        return pts

    def lidar_detect_pick(self, timeout=LIDAR_PICK_TIMEOUT, prior_xy=None):
        """Après StandDown : clustering près du prior cam → (x,y,z,n) ou None."""
        self._lidar_pick = None
        self._cam_prior_xy = prior_xy

        # Publie prior pour obstacle_node (service)
        if prior_xy is not None:
            try:
                from geometry_msgs.msg import PoseStamped

                ps = PoseStamped()
                ps.header.stamp = self.get_clock().now().to_msg()
                ps.header.frame_id = "base_link"
                ps.pose.position.x = float(prior_xy[0])
                ps.pose.position.y = float(prior_xy[1])
                ps.pose.position.z = 0.12
                ps.pose.orientation.w = 1.0
                pub = self.create_publisher(PoseStamped, "/go2/lidar_pick_prior", 10)
                for _ in range(3):
                    pub.publish(ps)
                    rclpy.spin_once(self, timeout_sec=0.05)
                print(
                    "  prior cam publié (%.2f, %.2f)" % (prior_xy[0], prior_xy[1])
                )
            except Exception as exc:
                print("  prior pub fail:", exc)

        # 1) Service obstacle_node si dispo (utilise prior souscrit)
        if self._pick_scan_cli.wait_for_service(timeout_sec=0.5):
            time.sleep(0.15)  # laisse le prior arriver
            fut = self._pick_scan_cli.call_async(Trigger.Request())
            t0 = time.time()
            while rclpy.ok() and time.time() - t0 < timeout:
                rclpy.spin_once(self, timeout_sec=0.05)
                if fut.done():
                    break
            try:
                resp = fut.result()
            except Exception as exc:
                print("  lidar service err:", exc)
                resp = None
            if resp is not None and resp.success:
                parts = {}
                for tok in (resp.message or "").split():
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        try:
                            parts[k] = float(v) if k != "n" else int(float(v))
                        except ValueError:
                            pass
                if "x" in parts and "y" in parts:
                    hit = (
                        parts["x"],
                        parts["y"],
                        parts.get("z", 0.1),
                        int(parts.get("n", 0)),
                    )
                    # Garde-fou : trop loin du prior cam → ignore
                    if prior_xy is not None:
                        d = math.hypot(hit[0] - prior_xy[0], hit[1] - prior_xy[1])
                        # Hesai : sac souvent à y≈-1 vs prior approach ≈-0.45 → OK jusqu'à ~1.0 m
                        if d > 1.05:
                            print(
                                "  lidar service trop loin du prior (d=%.2f) → reject → J0 cam"
                                % d
                            )
                            hit = None
                        else:
                            self._lidar_pick = hit
                            print(
                                "  lidar service → (%.2f, %.2f, %.2f) n=%d d_prior=%.2f"
                                % (hit[0], hit[1], hit[2], hit[3], d)
                            )
                            return hit
                    else:
                        self._lidar_pick = hit
                        print(
                            "  lidar service → (%.2f, %.2f, %.2f) n=%d"
                            % (hit[0], hit[1], hit[2], hit[3])
                        )
                        return hit

        # 2) Fallback local /lidar_points ancré prior
        if detect_pick_object is None:
            print("  lidar pick: go2_obstacles non importable")
            self._send_pick_udp(None)
            return None
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._lidar_cloud is None:
                continue
            pts = self._cloud_to_base_points(self._lidar_cloud)
            hit = detect_pick_object(pts, prior_xy=prior_xy, prior_radius=0.90)
            if hit is not None:
                self._lidar_pick = hit
                print(
                    "  lidar local → (%.2f, %.2f, %.2f) n=%d"
                    % (hit[0], hit[1], hit[2], hit[3])
                )
                self._send_pick_udp(hit)
                return hit
        print("  lidar pick: aucun cluster fiable près du prior → fallback séquence")
        self._send_pick_udp(None)
        return None

    def j0_for_pick(self, default_j0=None):
        """J0 : lidar > prior cam > default BAS1. Séquence toujours lancée."""
        if default_j0 is None:
            default_j0 = BAS1[0]
        if j0_from_base_xy is None:
            return float(default_j0)
        if self._lidar_pick is not None:
            bx, by = self._lidar_pick[0], self._lidar_pick[1]
            src = "lidar"
        elif getattr(self, "_cam_prior_xy", None) is not None:
            bx, by = self._cam_prior_xy
            src = "cam_prior"
        else:
            print("  J0 default=%.1f (pas de lidar ni prior)" % default_j0)
            return float(default_j0)
        j0 = j0_from_base_xy(
            bx,
            by,
            arm_x=ARM_BASE_X,
            arm_y=ARM_BASE_Y,
            j0_offset_deg=J0_OFFSET_DEG,
            j0_min_right=J0_MIN_RIGHT,
        )
        print(
            "  J0 %s=%.1f° (obj base %.2f, %.2f) · default=%.1f"
            % (src, j0, bx, by, default_j0)
        )
        return j0

    def _send_pick_udp(self, hit):
        """Envoie le cluster pick au PC pour markers Foxglove (:5012/:5013)."""
        now = time.time()
        sec = int(now)
        nsec = int((now - sec) * 1e9)
        payload = {
            "type": "lidar_pick",
            "frame_id": "base_link",
            "stamp_sec": sec,
            "stamp_nanosec": nsec,
            "found": hit is not None,
        }
        if hit is not None:
            payload.update(
                {
                    "x": float(hit[0]),
                    "y": float(hit[1]),
                    "z": float(hit[2]),
                    "n": int(hit[3]),
                }
            )
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(raw, (PICK_UDP_HOST, PICK_UDP_PORT))
            if PICK_UDP_PORT_UI != PICK_UDP_PORT:
                sock.sendto(raw, (PICK_UDP_HOST, PICK_UDP_PORT_UI))
            sock.close()
            print("  UDP lidar_pick → %s:%d" % (PICK_UDP_HOST, PICK_UDP_PORT))
        except OSError as exc:
            print("  UDP lidar_pick fail:", exc)

    def publish_pose(self, pose):
        safe = [clamp_angle(i, pose[i]) for i in range(7)]
        msg = Float64MultiArray()
        msg.data = [float(x) for x in safe]
        self.publisher.publish(msg)
        print("fpose " + " ".join("%6.1f" % x for x in safe))

    def publish_joint(self, joint_id, deg):
        deg = clamp_angle(int(joint_id), deg)
        msg = Float64MultiArray()
        msg.data = [float(joint_id), float(deg)]
        self.joint_publisher.publish(msg)
        print("J%d → %.1f" % (joint_id, deg))

    def spin_sleep(self, seconds):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.1)

    def err_arm(self, target, j1_ascend=None, j2_ascend=None):
        """Erreur max J0..J5. Si ascend : un dépassement vers le HAUT compte comme OK.

        J1 : plus petit = plus haut (HOME≈-87, grab≈+90)
        J2 : plus grand = plus haut (HOME≈+90, grab≈-90)
        → évite les sur-corrections qui redescendent après une remonte.
        """
        if self.current_angles is None:
            return 999.0
        errs = []
        for i in range(6):
            cur = self.current_angles[i]
            tgt = target[i]
            e = abs(cur - tgt)
            if i == 1 and j1_ascend and cur < tgt:
                e = 0.0  # déjà plus haut que la cible
            elif i == 2 and j2_ascend and cur > tgt:
                e = 0.0
            errs.append(e)
        return max(errs)

    def _prefer_up_cmd(self, target, j1_ascend, j2_ascend):
        """Consigne sans redescendre J1/J2 si déjà plus hauts que la cible."""
        cmd = [clamp_angle(i, target[i]) for i in range(7)]
        cur = self.current_angles
        if j1_ascend and cur[1] < cmd[1]:
            cmd[1] = clamp_angle(1, cur[1])
        if j2_ascend and cur[2] > cmd[2]:
            cmd[2] = clamp_angle(2, cur[2])
        return cmd

    def move_j0_only(
        self, j0_target, hold6=None, j1_hold=None, j2_hold=None, timeout=10.0
    ):
        """Tourne uniquement J0 ; reste du bras figé (comme remonte J1).

        j1_hold / j2_hold: hauteur transit (au-dessus panier), pas le feedback grab.
        """
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")
        arm = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
        j0 = clamp_angle(0, j0_target)
        if j1_hold is not None:
            # J1↓ = plus haut : ne jamais figer plus bas que la hauteur demandée
            arm[1] = clamp_angle(1, min(arm[1], float(j1_hold)))
        if j2_hold is not None:
            # J2↑ = plus haut : ne jamais figer plus bas que la hauteur demandée
            arm[2] = clamp_angle(2, max(arm[2], float(j2_hold)))
        j6 = (
            clamp_angle(6, hold6)
            if hold6 is not None
            else clamp_angle(6, self.current_angles[6])
        )
        pose = list(arm)
        pose[0] = j0
        pose.append(j6)
        validate_pose("place_j0", pose)
        print(
            "J0 only → %.1f (start=%.1f) · J1=%.1f J2=%.1f figés"
            % (j0, self.current_angles[0], pose[1], pose[2])
        )
        # Gros ΔJ0 : staged via move_to_staged sur cette pose
        self.move_to_staged(
            "place_j0", pose, max_step=MOVE_MAX_STEP, max_tries=8, must_arrive=True
        )

    def raise_over_basket(self, j1=PLACE_OVER_J1, j2=PLACE_OVER_J2, hold6=None):
        """Passe au-dessus du panier (J1+J2) avant le swing J0 / la plongée."""
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")
        pose = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
        pose[1] = clamp_angle(1, j1)
        pose[2] = clamp_angle(2, j2)
        j6 = (
            clamp_angle(6, hold6)
            if hold6 is not None
            else clamp_angle(6, self.current_angles[6])
        )
        pose.append(j6)
        validate_pose("place_over", pose)
        print(
            "place_over → J1=%.1f J2=%.1f (au-dessus panier)" % (pose[1], pose[2])
        )
        self.move_to_staged(
            "place_over",
            pose,
            max_step=MOVE_MAX_STEP,
            max_tries=8,
            must_arrive=True,
            prefer_up=True,
        )

    def remonte_j1_only(self, j1_target=REMONTE_J1, hold6=None, timeout=8.0):
        """Lève uniquement J1 ; J0/J2..J5 figés. Pas d'enable forcé / pas de multi-steps."""
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")
        arm = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
        j1 = clamp_angle(1, j1_target)
        j6 = (
            clamp_angle(6, hold6)
            if hold6 is not None
            else clamp_angle(6, self.current_angles[6])
        )
        pose = list(arm)
        pose[1] = j1
        pose.append(j6)
        validate_pose("remonte_j1", pose)
        print(
            "remonte J1 only → %.1f (start=%.1f) · bras figé"
            % (j1, self.current_angles[1])
        )
        self.publish_pose(pose)
        t0 = time.time()
        last_pub = t0
        # Serré : TOLERANCE=10° laissait sortir ~10° trop bas (J1 trop grand),
        # puis move_j0 figeait cette hauteur → bras "beaucoup baissé" vers le panier.
        settle = 2.0
        while rclpy.ok() and time.time() - t0 < timeout:
            self.spin_sleep(0.25)
            cur1 = self.current_angles[1]
            # Remonte : OK seulement si à la cible ou déjà plus haut (J1 plus petit)
            if cur1 <= j1 + settle:
                print("  J1=%.1f · OK (prefer up, cible=%.1f)" % (cur1, j1))
                break
            err = cur1 - j1
            print("  J1=%.1f · encore trop bas Δ=%.1f" % (cur1, err))
            now = time.time()
            if now - last_pub >= POSE_SETTLE:
                self.publish_pose(pose)
                last_pub = now
        else:
            print(
                "  ! remonte timeout · J1=%.1f cible=%.1f"
                % (self.current_angles[1], j1)
            )
        print(
            "OK remonte · "
            + " ".join("%6.1f" % x for x in self.current_angles)
        )

    def _j6_cmd(self, target_j6):
        # Pendant la prise : ne jamais rouvrir (même si la pose cible a un J6 plus ouvert).
        # Bug vu vers le panier : PLACE2 J6=-17 + hold plus faible → min() ouvrait la pince.
        if self.gripper_hold_deg is not None:
            return clamp_angle(6, float(self.gripper_hold_deg))
        return clamp_angle(6, target_j6)

    def move_to(
        self,
        name,
        target,
        max_tries=10,
        must_arrive=True,
        force_enable=False,
        prefer_up=False,
    ):
        """
        Une seule consigne cible, répétée jusqu'à arriver (ou max_tries).
        force_enable seulement après StandDown — sinon ça coupe la trajectoire.
        prefer_up=True uniquement en remonte/HOME — jamais en grab bas ni pose panier.
        """
        print("\n---- %s ----" % name)
        target = [clamp_angle(i, target[i]) for i in range(7)]
        target[6] = self._j6_cmd(target[6])
        validate_pose(name, target)
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")

        self.ensure_enable(force=force_enable)
        if force_enable:
            self.spin_sleep(0.5)

        j1_ascend = bool(prefer_up) and target[1] < self.current_angles[1]
        j2_ascend = bool(prefer_up) and target[2] > self.current_angles[2]
        if prefer_up:
            print("  prefer-up ON (remontée/HOME)")

        for k in range(1, max_tries + 1):
            rclpy.spin_once(self, timeout_sec=0.05)
            err = self.err_arm(target, j1_ascend=j1_ascend, j2_ascend=j2_ascend)
            j6 = "%.1f" % self._raw_angles[6] if self._raw_angles else "?"
            print(
                "  try %d/%d · err=%.1f° · J1=%.1f J2=%.1f J6=%s"
                % (
                    k,
                    max_tries,
                    err,
                    self.current_angles[1],
                    self.current_angles[2],
                    j6,
                )
            )
            if err <= TOLERANCE:
                print("  arrivé")
                break
            if prefer_up:
                cmd = self._prefer_up_cmd(target, j1_ascend, j2_ascend)
            else:
                cmd = target
            self.publish_pose(cmd)
            self.spin_sleep(POSE_SETTLE)
        else:
            err = self.err_arm(target, j1_ascend=j1_ascend, j2_ascend=j2_ascend)
            print(
                "  ! pas assez proche (err=%.1f°) · "
                % err
                + " ".join("%6.1f" % x for x in self.current_angles)
            )
            if must_arrive and err > TOLERANCE * 2:
                raise RuntimeError(
                    "pose '%s' non atteinte (err=%.1f°)" % (name, err)
                )

        print(
            "OK %s · " % name
            + " ".join("%6.1f" % x for x in self.current_angles)
        )

    def move_to_staged(
        self,
        name,
        target,
        max_step=MOVE_MAX_STEP,
        max_tries=8,
        must_arrive=True,
        prefer_up=False,
    ):
        """Découpe les gros sauts (surtout J1 HOME→bas) en paliers ≤ max_step.

        prefer_up=False par défaut : grab bas + pose panier restent précis
        (pas de sur-correction vers le haut).
        """
        target = [clamp_angle(i, target[i]) for i in range(7)]
        target[6] = self._j6_cmd(target[6])
        validate_pose(name, target)
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")

        j1_ascend = bool(prefer_up) and target[1] < self.current_angles[1]
        j2_ascend = bool(prefer_up) and target[2] > self.current_angles[2]
        stage = 0
        while rclpy.ok():
            cur = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
            err_now = self.err_arm(
                target, j1_ascend=j1_ascend, j2_ascend=j2_ascend
            )
            if err_now <= TOLERANCE:
                print("staged %s déjà proche (err=%.1f°)" % (name, err_now))
                break
            deltas = [target[i] - cur[i] for i in range(6)]
            if j1_ascend and cur[1] < target[1]:
                deltas[1] = 0.0
            if j2_ascend and cur[2] > target[2]:
                deltas[2] = 0.0
            max_d = max(abs(d) for d in deltas)
            if max_d <= TOLERANCE:
                print("staged %s OK (err=%.1f°)" % (name, err_now))
                break
            if max_d <= max_step:
                self.move_to(
                    name,
                    target,
                    max_tries=max_tries,
                    must_arrive=must_arrive,
                    prefer_up=prefer_up,
                )
                break
            scale = max_step / max_d
            inter = [clamp_angle(i, cur[i] + deltas[i] * scale) for i in range(6)]
            inter.append(target[6])
            stage += 1
            print(
                "\n[staged %s #%d] maxΔ=%.1f° → J1 %.1f→%.1f J2 %.1f→%.1f"
                % (name, stage, max_d, cur[1], inter[1], cur[2], inter[2])
            )
            self.move_to(
                "%s_s%d" % (name, stage),
                inter,
                max_tries=max_tries,
                must_arrive=False,
                prefer_up=prefer_up,
            )

    def open_gripper_max(self, target=GRIPPER_OPEN, tries=GRIPPER_OPEN_TRIES):
        """Ouvre la pince au max (J6) sans bouger le bras — avant la descente grab."""
        target = clamp_angle(6, target)
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")
        self.gripper_hold_deg = None
        arm = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
        print(
            "pince OPEN max → %.1f (start=%.1f) — bras immobile"
            % (target, self.current_angles[6])
        )
        last = float(self.current_angles[6])
        for i in range(1, tries + 1):
            self.publish_pose(arm + [target])
            self.spin_sleep(POSE_SETTLE)
            rclpy.spin_once(self, timeout_sec=0.05)
            last = float(self.current_angles[6])
            err = abs(last - target)
            print("  open %d/%d · J6=%.1f · err=%.1f" % (i, tries, last, err))
            if err <= GRIPPER_REACH_TOL:
                print("  ouverte")
                return "open"
        print("  ! ouverture incomplète · J6=%.1f (consigne %.1f)" % (last, target))
        if abs(last - target) > 15.0:
            print("  → possible décalage encodeur J6 (clearAngle / recalib)")
        return "open_partial"

    def close_gripper_detect_grasp(self, target=GRIPPER_CLOSE, pulses=4):
        """
        Ferme par fpose seule (pas de fjoint : bloquait le bus 6 s / ERR).
        Stall + progrès = prise. Bras figé à la pose actuelle.
        À n'appeler qu'une fois en pose grab.
        """
        target = clamp_angle(6, target)
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")

        start = float(self.current_angles[6])
        arm = [clamp_angle(i, self.current_angles[i]) for i in range(6)]
        print(
            "pince close → %.1f (start=%.1f) — bras immobile, fpose only"
            % (target, start)
        )

        prev = start
        stall_n = 0
        last = start

        for i in range(1, pulses + 1):
            self.publish_pose(arm + [target])
            self.spin_sleep(POSE_SETTLE)

            rclpy.spin_once(self, timeout_sec=0.05)
            last = float(self.current_angles[6])
            delta = abs(last - prev)
            err = abs(last - target)
            progress = start - last
            print(
                "  pulse %d/%d · J6=%.1f · Δ=%.1f · err=%.1f · prog=%.1f"
                % (i, pulses, last, delta, err, progress)
            )

            if err <= GRIPPER_REACH_TOL:
                self.gripper_hold_deg = target
                print("  fermée")
                return "closed"

            if delta <= GRIPPER_STALL_EPS:
                stall_n += 1
            else:
                stall_n = 0
            prev = last

            if (
                stall_n >= GRIPPER_STALL_NEEDED
                and progress >= GRIPPER_MIN_PROGRESS
            ):
                hold = clamp_angle(6, last - GRIPPER_SQUEEZE)
                self.gripper_hold_deg = hold
                print("  PRISE — hold J6=%.1f" % hold)
                self.publish_pose(arm + [hold])
                self.spin_sleep(POSE_SETTLE)
                return "grasped"

        progress = start - last
        if progress >= GRIPPER_MIN_PROGRESS:
            hold = clamp_angle(6, last - GRIPPER_SQUEEZE)
            self.gripper_hold_deg = hold
            print("  PRISE soft — hold J6=%.1f" % hold)
            self.publish_pose(arm + [hold])
            self.spin_sleep(POSE_SETTLE)
            return "grasped_soft"

        print("  ! pas de fermeture nette · J6=%.1f" % last)
        self.gripper_hold_deg = None
        return "no_motion"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-lie", action="store_true")
    ap.add_argument("--lie-only", action="store_true")
    ap.add_argument(
        "--home",
        action="store_true",
        help="Reset bras vers pose de départ (pas de StandDown / grab)",
    )
    ap.add_argument("--prior-x", type=float, default=None, help="objet cam base_link X")
    ap.add_argument("--prior-y", type=float, default=None, help="objet cam base_link Y")
    ap.add_argument("--prior-z", type=float, default=None, help="objet cam base_link Z")
    args = ap.parse_args()

    if args.home:
        print("\n===== D1 RESET HOME =====\n")
        validate_pose("home", POSES["home"])
        print("OK home")
        rclpy.init()
        node = BrasSequenceV2()
        try:
            node.wait_connected()
            node.gripper_hold_deg = None
            print("\n[home] clear lidar : J1 → %.1f" % RESET_J1_CLEAR)
            node.remonte_j1_only(j1_target=RESET_J1_CLEAR, hold6=None)
            node.spin_sleep(0.3)
            print("\n[home] pose départ")
            node.move_to_staged(
                "home",
                POSES["home"],
                max_step=MOVE_MAX_STEP,
                max_tries=10,
                must_arrive=False,
                prefer_up=True,
            )
            node.spin_sleep(0.5)
            print("\n===== HOME OK (bras en couple) =====\n")
        except KeyboardInterrupt:
            print("\nARRET")
        except Exception as exc:
            print("\nHOME ARRETE :", exc)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return

    print("\n===== SEQUENCE D1 v2 (simple) =====\n")
    lie = not args.no_lie
    arm = not args.lie_only

    if arm:
        for n, p in POSES.items():
            validate_pose(n, p)
            print("OK", n)

    rclpy.init()
    node = BrasSequenceV2()

    try:
        if arm:
            node.wait_connected()
        else:
            t0 = time.time()
            while (
                node.sport_pub.get_subscription_count() < 1
                and time.time() - t0 < 5.0
                and rclpy.ok()
            ):
                rclpy.spin_once(node, timeout_sec=0.1)

        # 1) Coucher
        if lie:
            print("\n[1] StandDown")
            node.go2_lie_down()
            # Re-couple après lie : sinon bas1 reste figé plusieurs tries.
            node.ensure_enable(force=True)
            node.spin_sleep(1.0)
        else:
            print("\n[1] --no-lie")

        if args.lie_only:
            print("\n===== lie-only OK =====\n")
            return

        # 1b) Accroupi : lidar près du prior cam → J0 ; sinon J0 prior cam / défaut
        bas1 = list(POSES["bas1"])
        bas2 = list(POSES["bas_ouvert"])
        prior_xy = None
        if args.prior_x is not None and args.prior_y is not None:
            prior_xy = (float(args.prior_x), float(args.prior_y))
            print(
                "\n[1b] prior cam base=(%.2f, %.2f, %.2f)"
                % (
                    prior_xy[0],
                    prior_xy[1],
                    float(args.prior_z) if args.prior_z is not None else 0.12,
                )
            )
        if ENABLE_LIDAR_PICK and lie:
            print("[1b] Lidar pick scan (accroupi, ancré prior cam)")
            node.spin_sleep(0.5)
            hit = node.lidar_detect_pick(
                timeout=LIDAR_PICK_TIMEOUT, prior_xy=prior_xy
            )
            j0 = node.j0_for_pick(default_j0=bas1[0])
            bas1[0] = clamp_angle(0, j0)
            bas2[0] = clamp_angle(0, j0)
            if hit is not None:
                print(
                    "  poses grab J0=%.1f lidar=(%.2f,%.2f)"
                    % (bas1[0], hit[0], hit[1])
                )
            else:
                print(
                    "  séquence quand même · J0=%.1f (prior/défaut)"
                    % bas1[0]
                )
            validate_pose("bas1_lidar", bas1)
            validate_pose("bas2_lidar", bas2)
        else:
            print("\n[1b] Lidar pick skip (ENABLE=%s lie=%s)" % (ENABLE_LIDAR_PICK, lie))
            if prior_xy is not None and j0_from_base_xy is not None:
                j0 = j0_from_base_xy(
                    prior_xy[0],
                    prior_xy[1],
                    j0_offset_deg=J0_OFFSET_DEG,
                    j0_min_right=J0_MIN_RIGHT,
                )
                bas1[0] = clamp_angle(0, j0)
                bas2[0] = clamp_angle(0, j0)
                print("  J0 from cam prior only = %.1f" % bas1[0])

        # 2) Ouvrir pince au max AVANT de descendre
        print("\n[2] Ouvrir pince au max")
        print("  →", node.open_gripper_max(target=GRIPPER_OPEN))

        # 3) Descente step1 puis step2 — staged car J1 fait ~180° depuis HOME.
        #    J0 déjà aligné sur l'objet lidar → puis baisser / attraper.
        print("\n[3a] Baisser bras (step1, staged) J0=%.1f" % bas1[0])
        node.move_to_staged(
            "bas1", bas1, max_step=MOVE_MAX_STEP, max_tries=8, must_arrive=True
        )
        print("\n[3b] Baisser bras (step2 / grab) J0=%.1f" % bas2[0])
        node.move_to_staged(
            "bas_ouvert",
            bas2,
            max_step=MOVE_MAX_STEP,
            max_tries=8,
            must_arrive=True,
        )

        # 4) Attendre avant de pincer — uniquement une fois en position
        print("\n[4] Attente avant pince (%.1fs)" % WAIT_BEFORE_GRIP)
        node.spin_sleep(WAIT_BEFORE_GRIP)

        # 5) Pincer (bras figé). Si J6 ne va pas à CLOSE → objet saisi, on garde.
        print("\n[5] Fermer pince")
        result = node.close_gripper_detect_grasp(
            target=GRIPPER_CLOSE, pulses=4
        )
        print("  →", result)
        # Laisse le bridge finir la file avant la remonte (évite mouvements après coup)
        print("  pause bus 2s")
        node.spin_sleep(2.0)

        # 6) Remonter : 1× J1 → 35°, reste figé (évite allers-retours move_to/enable).
        print("\n[6] Remonter le bras (J1 only)")
        node.remonte_j1_only(j1_target=REMONTE_J1, hold6=node.gripper_hold_deg)
        node.spin_sleep(1.0)

        # 7) Remonter le chien — bras reste en couple
        if lie:
            print("\n[7] Remonter le chien (bras tenu)")
            node.go2_stand_up()
            node.ensure_enable(force=True)
            node.spin_sleep(0.5)

        # 8) Déposer : d'abord AU-DESSUS du panier, swing J0, puis plongée PLACE2
        print(
            "\n[8a] Au-dessus panier : J1 → %.1f · J2 → %.1f"
            % (PLACE_OVER_J1, PLACE_OVER_J2)
        )
        node.raise_over_basket(
            j1=PLACE_OVER_J1, j2=PLACE_OVER_J2, hold6=node.gripper_hold_deg
        )
        node.spin_sleep(0.3)
        print(
            "\n[8b] Swing J0 → %.1f (hauteur tenue J1=%.1f J2=%.1f)"
            % (PLACE_J0, PLACE_OVER_J1, PLACE_OVER_J2)
        )
        node.move_j0_only(
            PLACE_J0,
            hold6=node.gripper_hold_deg,
            j1_hold=PLACE_OVER_J1,
            j2_hold=PLACE_OVER_J2,
        )
        print("\n[8c] Plongée place2 (dépose)")
        place2 = list(PLACE2)
        if node.gripper_hold_deg is not None:
            place2[6] = clamp_angle(6, node.gripper_hold_deg)
        node.move_to_staged(
            "place2",
            place2,
            max_step=MOVE_MAX_STEP,
            max_tries=8,
            must_arrive=True,
            prefer_up=False,  # plongée : autoriser J1/J2 à descendre depuis OVER
        )
        print("\n[8d] Ouvrir pince (lâcher)")
        node.gripper_hold_deg = None
        print("  →", node.open_gripper_max(target=GRIPPER_OPEN))
        node.spin_sleep(0.5)

        # 9) Reset HOME — lever J1 d’abord pour ne pas cogner le lidar
        print("\n[9a] Clear lidar : J1 → %.1f" % RESET_J1_CLEAR)
        node.remonte_j1_only(j1_target=RESET_J1_CLEAR, hold6=None)
        node.spin_sleep(0.3)
        print("\n[9b] Reset HOME")
        node.move_to_staged(
            "home",
            POSES["home"],
            max_step=MOVE_MAX_STEP,
            max_tries=10,
            must_arrive=False,
            prefer_up=True,
        )
        node.spin_sleep(0.5)

        print("\n===== SEQUENCE TERMINEE (dépose + HOME, bras en couple) =====\n")

    except KeyboardInterrupt:
        print("\nARRET")
    except Exception as exc:
        print("\nSEQUENCE ARRETEE :", exc)
        try:
            if lie and arm and not args.lie_only:
                node.go2_stand_up()
        except Exception:
            pass
    finally:
        # Pas de release — on garde le couple / la prise
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
