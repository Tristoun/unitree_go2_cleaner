#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool


# ============================================================
# LIMITES DU BRAS D1
# ============================================================

MIN_ANGLE = [-135.0, -90.0, -90.0, -135.0, -90.0, -135.0, -20.0]
MAX_ANGLE = [ 135.0,  90.0,  90.0,  135.0,  90.0,  135.0,  50.0]

# Le driver refuse normalement un changement > 20°.
# On utilise une marge de sécurité et on découpe en pas de 15°.
MAX_STEP = 15.0

# Tolérance pour considérer une position atteinte
# (alignée sur d1_cli close_enough = 3°)
TOLERANCE = 3.0

# Temps maximum pour atteindre une position intermédiaire
TIMEOUT = 20.0


# ============================================================
# TES POSITIONS
# ============================================================

POSES = {
    "bras_leve": [
        0.7,
        -15.1,
        34.7,
        -0.7,
        77.3,
        -0.9,
        -0.3
    ],

    "bras_a_droite": [
        85.6,
        16.3,
        -18.3,
        9.3,
        88.2,       # <-- HORS LIMITE : J4 max = 90
        -3.2,
        -0.3
    ],

    "pince_ouverte": [
        87.5,
        9.3,
        -4.7,
        10.9,
        88.2,
        -3.3,
        45.0      # <-- HORS LIMITE : J6 max = 50
    ],

    "recuperation": [
        94.6,
        88.0,      # sous la butée 90° (sinon le hold dérive et faux timeout)
        6.6,
        3.2,
        -9.8,
        0.3,
        45.0
    ],

    "objet_attrape": [
        94.6,
        88.0,
        6.6,
        3.2,
        -9.6,
        0.2,
       -15.0        # consigne pince — on attend bien J6
    ],
}


# ============================================================
# VALIDATION
# ============================================================

def validate_pose(name, pose):
    if len(pose) != 7:
        raise ValueError(
            f"La pose '{name}' ne contient pas 7 valeurs."
        )

    for i, angle in enumerate(pose):
        if angle < MIN_ANGLE[i] or angle > MAX_ANGLE[i]:
            raise ValueError(
                f"\nPOSE INVALIDE : {name}\n"
                f"J{i} = {angle}°\n"
                f"Limite autorisée : {MIN_ANGLE[i]}° à {MAX_ANGLE[i]}°\n"
            )


def validate_all_poses():
    print("\n===== VERIFICATION DES POSES =====")

    for name, pose in POSES.items():
        validate_pose(name, pose)
        print(f"OK : {name}")

    print("Toutes les poses sont valides.\n")


# ============================================================
# OUTILS
# ============================================================

def distance_pose(a, b):
    return max(abs(a[i] - b[i]) for i in range(7))


def interpolate_pose(start, target):
    """
    Découpe le déplacement en plusieurs petites poses.
    Aucune articulation ne bouge de plus de MAX_STEP degrés
    entre deux commandes.
    """

    max_difference = max(
        abs(target[i] - start[i])
        for i in range(7)
    )

    number_of_steps = max(
        1,
        math.ceil(max_difference / MAX_STEP)
    )

    poses = []

    for step in range(1, number_of_steps + 1):
        ratio = step / number_of_steps

        intermediate = [
            start[i] + (target[i] - start[i]) * ratio
            for i in range(7)
        ]

        poses.append(intermediate)

    return poses


# ============================================================
# NODE ROS
# ============================================================

class BrasSequence(Node):

    def __init__(self):
        super().__init__("bras_sequence")

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/d1/cmd_degrees",
            10
        )
        # Un seul axe (pince) : plus fiable que pose J0..J6.
        self.joint_publisher = self.create_publisher(
            Float64MultiArray,
            "/d1/cmd_joint",
            10
        )

        self.current_angles = None

        self.subscription = self.create_subscription(
            Float64MultiArray,
            "/d1/joint_degrees",
            self.feedback_callback,
            qos_profile_sensor_data
        )

        self.enable_cli = self.create_client(SetBool, "/d1/enable")

    def feedback_callback(self, msg):
        if len(msg.data) == 7:
            self.current_angles = list(msg.data)

    def wait_connected(self, timeout=8.0):
        """Attendre feedback + matching publishers + couple moteurs."""
        print("Connexion au bridge D1...")
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            feedback_ok = self.current_angles is not None
            pose_ok = self.publisher.get_subscription_count() >= 1
            joint_ok = self.joint_publisher.get_subscription_count() >= 1
            if feedback_ok and pose_ok and joint_ok:
                break
        else:
            raise RuntimeError(
                "Bridge D1 injoignable (feedback ou /d1/cmd_* non matchés). "
                "Lance: ros2 launch d1_arm d1.launch.py"
            )

        if not self.enable_cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("Service /d1/enable absent.")

        req = SetBool.Request()
        req.data = True
        fut = self.enable_cli.call_async(req)
        t1 = time.time()
        while rclpy.ok() and not fut.done() and time.time() - t1 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not fut.done() or not fut.result().success:
            raise RuntimeError("Impossible d'activer le couple (/d1/enable).")

        print(
            "Bridge OK · couple ON · position : "
            + " ".join(f"{x:6.1f}" for x in self.current_angles)
        )

    def publish_pose(self, pose):
        msg = Float64MultiArray()
        msg.data = [float(x) for x in pose]

        # Double publish : évite la perte si le matching DDS est frais.
        self.publisher.publish(msg)
        time.sleep(0.05)
        rclpy.spin_once(self, timeout_sec=0.0)
        self.publisher.publish(msg)

        print(
            "Commande : "
            + " ".join(f"{x:6.1f}" for x in pose)
        )

    def publish_joint(self, joint_id, deg):
        msg = Float64MultiArray()
        msg.data = [float(joint_id), float(deg)]
        self.joint_publisher.publish(msg)
        time.sleep(0.05)
        rclpy.spin_once(self, timeout_sec=0.0)
        self.joint_publisher.publish(msg)
        print(f"Commande J{joint_id} : {deg:6.1f}")

    def wait_for_feedback(self, target, check_joints=None):
        # N'exiger que les axes qui doivent bouger : un J1 à la
        # butée qui dérive de 2–3° ne doit pas masquer J6.
        checked = list(check_joints) if check_joints is not None else list(range(7))
        if not checked:
            return True

        start_time = time.time()

        while rclpy.ok():

            rclpy.spin_once(self, timeout_sec=0.1)

            if self.current_angles is not None:

                error = max(
                    abs(self.current_angles[i] - target[i])
                    for i in checked
                )

                if error <= TOLERANCE:
                    return True

            if time.time() - start_time > TIMEOUT:
                if self.current_angles is not None:
                    parts = []
                    for i in checked:
                        parts.append(
                            "J%d=%.1f° (cible %.1f, lu %.1f)"
                            % (
                                i,
                                abs(self.current_angles[i] - target[i]),
                                target[i],
                                self.current_angles[i],
                            )
                        )
                    print("Erreur max restante : " + " | ".join(parts))
                return False

        return False

    def move_to_pose(self, name, target):

        print("\n--------------------------------")
        print(f"Déplacement vers : {name}")
        print("--------------------------------")

        validate_pose(name, target)

        # Si on ne connaît pas encore la position actuelle,
        # on attend un retour du bras.
        if self.current_angles is None:

            print("Attente du retour de position...")

            start = time.time()

            while (
                self.current_angles is None
                and time.time() - start < 3.0
                and rclpy.ok()
            ):
                rclpy.spin_once(self, timeout_sec=0.1)

        if self.current_angles is None:
            raise RuntimeError(
                "Impossible de recevoir la position actuelle du bras."
            )

        start_pose = list(self.current_angles)

        print(
            "Position actuelle : "
            + " ".join(f"{x:6.1f}" for x in start_pose)
        )

        # Axes qui changent vraiment sur ce move (consigne à réaliser).
        moving = [
            i for i in range(7)
            if abs(target[i] - start_pose[i]) > 1.0
        ]
        if not moving:
            print("Déjà à la cible.")
            return

        print(
            "Axes suivis : "
            + ", ".join(f"J{i}" for i in moving)
        )

        intermediate_poses = interpolate_pose(
            start_pose,
            target
        )

        print(
            f"{len(intermediate_poses)} commande(s) "
            f"intermédiaire(s)"
        )

        # Pince seule → /d1/cmd_joint (funcode 1), plus fiable que pose.
        gripper_only = moving == [6]

        for index, pose in enumerate(intermediate_poses):

            print(
                f"\nEtape {index + 1}/{len(intermediate_poses)}"
            )

            if gripper_only:
                self.publish_joint(6, pose[6])
            else:
                self.publish_pose(pose)

            if not self.wait_for_feedback(pose, check_joints=moving):
                print(
                    "\nATTENTION : le bras n'a pas atteint "
                    "la position demandée dans le délai."
                )

                raise RuntimeError(
                    "Séquence arrêtée pour sécurité."
                )

            time.sleep(0.2)

        print(
            f"Position '{name}' atteinte "
            f"(J6={self.current_angles[6]:.1f}°)."
            if self.current_angles is not None
            else f"Position '{name}' atteinte."
        )


# ============================================================
# SEQUENCE COMPLETE
# ============================================================

def main():

    print("\n")
    print("==========================================")
    print("      SEQUENCE AUTOMATIQUE BRAS D1")
    print("==========================================")

    # Vérification AVANT de toucher au robot
    validate_all_poses()

    rclpy.init()

    node = BrasSequence()

    try:

        node.wait_connected()

        print("\nLa séquence va commencer.")

        # ====================================================
        # 1. Bras levé
        # ====================================================

        node.move_to_pose(
            "bras_leve",
            POSES["bras_leve"]
        )

        time.sleep(1.0)

        # ====================================================
        # 2. Bras à droite
        # ====================================================

        node.move_to_pose(
            "bras_a_droite",
            POSES["bras_a_droite"]
        )

        time.sleep(1.0)

        # ====================================================
        # 3. Ouvrir la pince
        # ====================================================

        node.move_to_pose(
            "pince_ouverte",
            POSES["pince_ouverte"]
        )

        time.sleep(1.0)

        # ====================================================
        # 4. Descendre pour récupérer le déchet
        # ====================================================

        node.move_to_pose(
            "recuperation",
            POSES["recuperation"]
        )

        time.sleep(1.0)

        # ====================================================
        # 5. Fermer la pince (consigne J6=0, suivie jusqu'à tolérance)
        # ====================================================

        node.move_to_pose(
            "objet_attrape",
            POSES["objet_attrape"]
        )

        print("\n==========================================")
        print("       SEQUENCE TERMINEE")
        print("==========================================\n")

    except KeyboardInterrupt:

        print("\n\nARRET DEMANDE PAR L'UTILISATEUR.")

    except Exception as e:

        print("\n")
        print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
        print("SEQUENCE ARRETEE")
        print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
        print(str(e))

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
