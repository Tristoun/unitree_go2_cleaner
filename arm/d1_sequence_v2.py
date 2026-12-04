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
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

try:
    from unitree_api.msg import Request
except ImportError:
    from unitree_go.msg import Request


MIN_ANGLE = [-135.0, -90.0, -90.0, -135.0, -90.0, -135.0, -20.0]
MAX_ANGLE = [135.0, 90.0, 90.0, 135.0, 90.0, 135.0, 50.0]

TOLERANCE = 10.0
POSE_SETTLE = 2.2
WAIT_BEFORE_GRIP = 1.5

GRIPPER_OPEN = 50.0  # butée firmware max (d1_cli / bridge)
GRIPPER_CLOSE = -15.0
GRIPPER_REACH_TOL = 5.0
GRIPPER_STALL_EPS = 1.5
GRIPPER_STALL_NEEDED = 2
GRIPPER_MIN_PROGRESS = 8.0
GRIPPER_SQUEEZE = 2.0
GRIPPER_OPEN_TRIES = 6

SPORT_STAND_DOWN = 1005
SPORT_RECOVERY_STAND = 1006
SPORT_BALANCE_STAND = 1002

# Pose grab fine-tune : un peu plus loin, plus droit / pince plus verticale au sol.
# J1↑ reach, J2↓ coude moins plié, J4↑ inclinaison pince vers la verticale.
GRAB = [85.6, 62.0, 27.0, 8.5, 22.0, -14.8]
# Pose repliée / départ (feedback type: J1≈-87 J2≈92 — J2 clampé à 90).
HOME = [-1.7, -87.2, 90.0, 1.7, 10.1, -19.9, 19.2]
POSES = {
    "bas_ouvert": GRAB + [GRIPPER_OPEN],
    # Anti-plongeon : 1) lever vertical (même coude/pince que grab),
    # 2) plier doucement déjà haut, 3) remonte finale.
    "leve": [85.6, 40.0, 27.0, 8.5, 22.0, -14.8, GRIPPER_CLOSE],
    "leve2": [85.6, 36.0, 20.0, 8.5, 24.0, -14.8, GRIPPER_CLOSE],
    "remonte": [85.6, 35.0, 12.0, 8.5, 26.0, -14.8, GRIPPER_CLOSE],
    "home": list(HOME),
}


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

    def err_arm(self, target):
        if self.current_angles is None:
            return 999.0
        return max(abs(self.current_angles[i] - target[i]) for i in range(6))

    def _j6_cmd(self, target_j6):
        if self.gripper_hold_deg is None:
            return clamp_angle(6, target_j6)
        return clamp_angle(
            6, min(float(self.gripper_hold_deg), float(target_j6))
        )

    def move_to(self, name, target, max_tries=10, must_arrive=True):
        """
        Une seule consigne cible, répétée jusqu'à arriver (ou max_tries).
        Pas d'intermédiaires → pas d'aller-retour.
        """
        print("\n---- %s ----" % name)
        target = [clamp_angle(i, target[i]) for i in range(7)]
        target[6] = self._j6_cmd(target[6])
        validate_pose(name, target)
        if self.current_angles is None:
            raise RuntimeError("pas de feedback bras")

        self.ensure_enable(force=True)
        self.spin_sleep(0.3)

        for k in range(1, max_tries + 1):
            rclpy.spin_once(self, timeout_sec=0.05)
            err = self.err_arm(target)
            j6 = "%.1f" % self._raw_angles[6] if self._raw_angles else "?"
            print(
                "  try %d/%d · err=%.1f° · J1=%.1f J6=%s"
                % (k, max_tries, err, self.current_angles[1], j6)
            )
            if err <= TOLERANCE:
                print("  arrivé")
                break
            self.publish_pose(target)
            self.spin_sleep(POSE_SETTLE)
        else:
            err = self.err_arm(target)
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
            print("\n[home] pose départ")
            node.move_to("home", POSES["home"], max_tries=10, must_arrive=False)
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
        else:
            print("\n[1] --no-lie")

        if args.lie_only:
            print("\n===== lie-only OK =====\n")
            return

        # 2) Ouvrir pince au max AVANT de descendre (pas de fermeture avant grab)
        print("\n[2] Ouvrir pince au max")
        print("  →", node.open_gripper_max(target=GRIPPER_OPEN))

        # 3) Descendre en pose grab (pince déjà ouverte, on ne ferme pas)
        print("\n[3] Descendre (grab, pince ouverte)")
        node.move_to(
            "bas_ouvert", POSES["bas_ouvert"], max_tries=10, must_arrive=True
        )

        # 4) Attendre avant de pincer — uniquement une fois en position
        print("\n[4] Attente avant pince (%.1fs)" % WAIT_BEFORE_GRIP)
        node.spin_sleep(WAIT_BEFORE_GRIP)

        # 5) Pincer (bras déjà en bas, ne bouge plus)
        print("\n[5] Pincer")
        result = node.close_gripper_detect_grasp(
            target=GRIPPER_CLOSE, pulses=4
        )
        print("  →", result)
        # Laisse le bridge finir la file avant la remonte (évite mouvements après coup)
        print("  pause bus 2s")
        node.spin_sleep(2.0)

        # 6) Remonter sans plonger / ramener trop tôt : lever → plier haut → remonte
        print("\n[6] Remonter le bras")
        hold6 = node.gripper_hold_deg
        for name in ("leve", "leve2", "remonte"):
            pose = list(POSES[name])
            if hold6 is not None:
                pose[6] = hold6
            node.move_to(name, pose, max_tries=4, must_arrive=False)
        node.spin_sleep(1.0)

        # 7) Remonter le chien — bras reste en couple
        if lie:
            print("\n[7] Remonter le chien (bras tenu)")
            node.go2_stand_up()

        print("\n===== SEQUENCE TERMINEE (bras toujours en couple) =====\n")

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
