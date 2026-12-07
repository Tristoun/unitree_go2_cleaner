# Bras Unitree D1 sur le Go2

Le bras n’est pas un nœud ROS. Sa carte (`192.168.123.100`) parle **CycloneDDS domaine 0** sur l’Ethernet interne du chien. Le programme `d1`, sur le Jetson, est le seul processus qui écrit sur ce bus. ROS 2 Foxy est un second processus, qui lui parle en TCP sur `127.0.0.1`.

MoveIt 2 n’est pas branché. La suite est en bas de ce fichier.

```
PC  --wifi 192.168.23.0/24-->  Jetson (unitree@192.168.23.251)
                                  d1          DDS domaine 0, eth0
                                  d1_bridge   ROS 2 Foxy
                                  | TCP 127.0.0.1:5591
                                  eth0 192.168.123.18
                                       |
                                  carte bras 192.168.123.100
                                  topics rt/arm_Command , rt/arm_Feedback
```

Le PC de dev n’a pas de route vers `192.168.123.0/24`. Tout ordre au bras part du Jetson.

## Deux façons de bouger

### Sans ROS, en SSH

```bash
ssh unitree@192.168.23.251          # mot de passe 123, au prompt Foxy/Noetic taper 1
D1=~/pfe_ws/install/d1_arm/lib/d1_arm/d1

$D1 status                          # angles en degrés
$D1 play                            # clavier
$D1 nudge 0 10                      # J0 +10°, plafond 20° sans --yes
$D1 joint 4 15                      # J4 vers 15°
$D1 release                         # moteurs libres
```

`play` : `0`–`6` choisit l’axe, `a`/`d` ou flèches font −10°/+10°, `s` affiche l’état, `r` lâche, `e` remet le couple, `q` quitte. Chaque appui reste à 20° ou moins de la position mesurée.

| Commande | Effet |
|---|---|
| `status` | angles, `power`, `enable`, `error` |
| `power on` | `power_status` passe à 1. `power off` ne le ramène pas à 0 : le firmware le laisse à 1 |
| `enable [mode]` | couple. Défaut `5000`. Sous `1000` les moteurs sont libres |
| `release` | `enable 0` |
| `joint <id> <deg>` | un axe, absolu, degrés |
| `nudge <id> <delta>` | relatif |
| `pose <7 degrés>` | J0..J6 ensemble |
| `sweep` | chaque axe d’environ 12°, puis retour |
| `play` | clavier, terminal réel obligatoire |
| `zero --yes` | grand mouvement usine, à ne pas lancer depuis la pose pliée |
| `serve` | écoute TCP pour le pont ROS |

Un pas de plus de 20° est refusé, sauf `--yes` (`nudge`, `joint`, `pose`). `play` et `sweep` appliquent eux-mêmes ce plafond.

### Avec ROS 2 Foxy

```bash
ssh unitree@192.168.23.251
source ~/pfe_ws/scripts/env_foxy.sh
ros2 launch d1_arm d1.launch.py
```

Ça lance deux processus :

1. `d1 serve --iface eth0` — DDS vers le bras, TCP `127.0.0.1:5591`.
2. `d1_bridge.py` — nœud rclpy `d1_bridge`. Il ne charge pas la lib DDS du SDK.

Un seul des deux peut tourner. `d1 play` et `ros2 launch` en même temps s’écrivent dessus sur le même topic DDS.

## Pourquoi deux processus

Le binaire `d1` est lié à la `libddsc` 0.10.2 du SDK Unitree (`~/unitree_sdk2/thirdparty/lib/aarch64`), en RPATH. ROS 2 Foxy, lui, doit charger la Cyclone 0.10 compilée dans `~/cyclonedds_ws`. Une autre `libddsc` dans `/usr/local/lib` fait avorter rclpy (`std::bad_alloc`). Les deux ne partagent pas un processus.

`d1` efface `CYCLONEDDS_URI` avant d’ouvrir le domaine 0 sur `eth0`, pour ne pas hériter du XML wifi du Go2. Le pont ROS garde ce XML : l’interface déclarée dedans est `eth0`.

## Format DDS (ce que la carte comprend)

Topic commande : `rt/arm_Command`. Topic retour : `rt/arm_Feedback`. Type IDL : `unitree_arm::msg::dds_::ArmString_`, un seul champ `data` (string). Dedans, du JSON. Les angles de ce JSON sont des **degrés**.

Chaque ordre est écrit trois fois, à 80 ms d’intervalle.

```json
{"seq":21,"address":1,"funcode":1,"data":{"id":0,"angle":10.000,"delay_ms":1500}}
```

| funcode | Rôle | `data` |
|---|---|---|
| 1 | un joint | `id`, `angle`, `delay_ms` |
| 2 | les sept | `mode`, `angle0` … `angle6`. `mode` 1 = lissage de trajectoire |
| 5 | couple de tous les joints | `mode` (entier transmis à `setDamping`) |
| 6 | alimentation | `power` 0 ou 1. Le firmware met `power_status` à 1 dans tous les cas |
| 7 | zéro usine | pas de `data`. Grand déplacement, environ 6 s |

`delay_ms` vaut 1500. Le contrôleur en fait la durée d’un trapèze (`setRawAngle`). Une valeur 0 est réécrite en 1 ms sur la carte, donc un à-coup.

Le couple envoyé avant chaque mouvement est **5000**.

- inférieur à 1000 : `enable_status` 0, moteurs libres, un ordre d’angle ne suit pas ;
- 80000 : `enable_status` passe à 1, mais les servos ne suivent pas un nouvel angle ;
- 5000 : `enable_status` 1 et l’axe suit.

Le couple est renvoyé avant chaque mouvement. Un `release` précédent reste en vigueur tant qu’on ne le renvoie pas.

Retour, environ 10 Hz, `address` 2 :

```json
{"seq":10,"address":2,"funcode":1,"data":{"angle0":1.1,"angle1":-87.2,"angle2":90.9,"angle3":-25.6,"angle4":15.1,"angle5":125.9,"angle6":-29.8}}
```

```json
{"seq":10,"address":2,"funcode":3,"data":{"enable_status":1,"power_status":1,"error_status":0}}
```

Sur cette carte, `error_status` reste à 0 pendant qu’un axe suit. La doc Unitree dit l’inverse (1 = normal). On ne s’en sert pas comme arrêt.

## Butées firmware

Appliquées par `marm_controller_node` avant `setRawAngle`. Le client refuse un ordre hors de ces bornes.

| Axe | Nom | Min | Max | Remarque sur ce bras |
|---|---|---|---|---|
| J0 | base | −135 | 135 | l’axe le plus visible, contre le support |
| J1 | épaule | −90 | 90 | souvent déjà vers −87 |
| J2 | coude | −90 | 90 | la lecture dépasse parfois +90. Un ordre sous 90 le décolle de la butée |
| J3 | avant-bras | −135 | 135 | |
| J4 | poignet | −90 | 90 | |
| J5 | rotation | −135 | 135 | souvent déjà vers +126 |
| J6 | pince | −20 | 50 | une lecture sous −20 est hors commande. Le plus fermé ordonnable est −20 |

La pose pliée habituelle est J1 vers −90, J2 vers +90, J5 vers +135. `zero` depuis là fait un grand balayage.

## Protocole TCP du `serve`

`127.0.0.1:5591` seulement. Une ligne, une commande, réponse `OK` ou `ERR …`. En parallèle, toutes les 100 ms :

```
STATE {"ready":true,"angles":[1.100,-87.200,90.900,-25.600,15.100,125.900,-29.800],"enable":1,"power":1,"error":0}
```

`angles` est en **degrés**, ordre J0..J6. Commandes acceptées : `status`, `power 0|1|on`, `enable <mode>`, `release`, `joint <id> <deg>`, `pose` suivi de 7 degrés. Les ordres `joint` et `pose` passent par le plafond de 20°.

## Format ROS 2

Nœud `d1_bridge`. QoS des publications : `qos_profile_sensor_data` (best effort, volatile, keep-last). Un `ros2 topic echo` Foxy sans `--once` (l’option n’existe pas) les voit. Un abonné reliable ne les voit pas.

### `/d1/joint_states`

`sensor_msgs/JointState`. Positions en **radians**. Vitesse et effort vides.

```yaml
name: [d1_J0, d1_J1, d1_J2, d1_J3, d1_J4, d1_J5, d1_J6]
position: [0.019, -1.522, 1.586, -0.447, 0.264, 2.197, -0.346]
```

### `/d1/joint_degrees`

`std_msgs/Float64MultiArray`, 7 valeurs, **degrés**, même ordre. C’est la copie directe du retour DDS.

### `/d1/cmd_joint`

`std_msgs/Float64MultiArray`, exactement 2 valeurs : `[id, degrés absolus]`.

```bash
ros2 topic pub --once /d1/cmd_joint std_msgs/msg/Float64MultiArray "{data: [0, 10.0]}"
```

### `/d1/cmd_degrees`

`std_msgs/Float64MultiArray`, exactement 7 valeurs, **degrés absolus** J0..J6. Traduit en `pose` (funcode 2, mode 1).

Les deux topics de commande sont en QoS par défaut (reliable). Le pont refuse un tableau de mauvaise taille, et le `serve` refuse un pas de plus de 20° sur un axe.

### Services

`std_srvs/SetBool`.

| Service | `data: true` | `data: false` |
|---|---|---|
| `/d1/power` | `power 1` | `power 0` (le statut firmware reste à 1) |
| `/d1/enable` | `enable 5000` (paramètre `stiffness`) | `release` |

```bash
ros2 service call /d1/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /d1/enable std_srvs/srv/SetBool "{data: false}"
```

Paramètres du pont : `host` (`127.0.0.1`), `port` (`5591`), `stiffness` (`5000`).

## Lancer et compiler

Sources : `src/d1_arm` de ce dépôt, copiées sur le Jetson dans `~/pfe_ws`. La compilation est sur le Jetson (aarch64) :

```bash
source /opt/ros/foxy/setup.bash
cd ~/pfe_ws
colcon build --packages-select d1_arm
```

L’avertissement `importlib_metadata.EntryPoints` vient des paquets Python utilisateur du Jetson. Le paquet `ament_cmake` se compile quand même.

`scripts/env_foxy.sh` source Foxy, Cyclone 0.10, `unitree_ros2` et l’install de `pfe_ws`. Il force `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` et met la lib Cyclone 0.10 en tête de `LD_LIBRARY_PATH`.

## Suite pour MoveIt 2

MoveIt 2 n’est pas installé. Le paquet Foxy disponible sur le Jetson est `ros-foxy-moveit` **2.2.3** (arm64). Il n’y a pas d’URDF du D1 sur la machine. Les topics actuels ne suffisent pas à `move_group`.

MoveIt 2.2 consomme :

- un URDF (et un SRDF) : chaînes, axes, limites ;
- `/joint_states` en radians, noms de joints de l’URDF ;
- une action `control_msgs/action/FollowJointTrajectory` pour exécuter le plan.

Aujourd’hui on a `/d1/joint_states` (autres noms, QoS sensor data) et deux topics de consigne en degrés, avec un plafond de 20° par ordre. Pas d’action de trajectoire, pas de modèle cinématique.

Ordre de travail :

1. **URDF** du D1, groupe `arm` = J0..J5, groupe `gripper` = J6. Limites articulaires = le tableau firmware ci-dessus (J6 de −20° à +50°, pas ±90°). `robot_state_publisher` publie le TF. Les noms de joints de l’URDF deviennent les `name` du `JointState`.
2. **Install Foxy MoveIt** sur le Jetson : `ros-foxy-moveit`. Le Setup Assistant de cette version génère le paquet de config (SRDF, cinématique KDL, OMPL). Le lancer sur le Jetson, pas sur le PC Ubuntu 24.04 : le PC n’est pas en Foxy.
3. **Un serveur d’action** `FollowJointTrajectory`, dans le processus ROS, qui parle au `d1 serve`. Pour chaque point de la trajectoire : radians → degrés, puis `pose` (funcode 2). Le plafond de 20° du `serve` doit être levé pour ce serveur, ou la trajectoire doit être redécoupée en pas de 20°. `delay_ms` vaut 1500 : envoyer un point MoveIt toutes les 50 ms se bat contre le trapèze de la carte. Envoyer les points espacés d’environ une seconde, ou baisser `delay_ms` dans un mode « suivi ».
4. **Retour d’état** sur `/joint_states`, noms de l’URDF, radians. Vérifier la QoS avec `ros2 topic info -v /joint_states` : l’abonné de MoveIt 2.2 et le publisher doivent se voir. Le topic `/d1/joint_states` peut rester pour le debug.
5. **`move_group` sur le Jetson**, à côté du pont, jamais dans le processus `d1`. RViz peut tourner sur le Jetson. Le XML Cyclone actuel ne sort que sur `eth0`, donc un RViz sur le PC en wifi ne voit pas ces topics tant que l’interface DDS n’est pas élargie.

Le chien et le bras partagent le domaine DDS 0 sur `eth0`, avec des noms de topics différents. MoveIt reste dans le processus ROS et n’ouvre pas `rt/arm_Command`.
