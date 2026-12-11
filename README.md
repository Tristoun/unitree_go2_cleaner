# unitree_go2_cleaner

Stack **robot** (Jetson Orin) pour un Unitree Go2 + bras D1 : patrouille, freinage lidar, vision YOLO embarquée, approche et ramassage.

Ce dépôt = workspace ROS 2 **Foxy** déployé sur le Jetson (`~/pfe_ws`).  
La partie **PC** (GUI Qt + décision pick + CSV) est dans  
[`lidar_dog`](https://github.com/Tristoun/lidar_dog) — voir aussi le kit  
[`KIT_TRANSMISSION.md`](https://github.com/Tristoun/lidar_dog/blob/main/KIT_TRANSMISSION.md).

---

## Rôle

| Sur ce repo (Jetson) | Sur `lidar_dog` (PC) |
|----------------------|----------------------|
| YOLO TensorRT / edge vision | Réception détections + tracker |
| Obstacles Hesai → UDP | Affichage + topics host |
| Path follower + ESTOP | GUI zone / path / heartbeat |
| `approach_pick` + séquence D1 | `pick_trigger` (validate, verify, CSV) |

**ROS 2 Foxy** ici, **Jazzy** sur le PC → pas de topics ROS transverses fiables. Les flux critiques passent en **UDP JSON**.

---

## Contenu du dépôt

| Chemin | Rôle |
|--------|------|
| `src/go2_bringup/` | Launch unique `robot.launch.py` (flags `ENABLE_*`) |
| `src/go2_camera_bridge/` | `edge_vision` (YOLO TRT) + `camera_bridge` legacy |
| `src/go2_obstacles/` | Clusters lidar + corridor avant → UDP |
| `src/go2_patrol_control/` | Suivi de path UDP, frein, watchdog PC |
| `src/go2_pick/` | Approche latérale + spawn séquence bras |
| `src/arm/` + `src/d1_arm/` | Pilotage D1 (`d1_sequence_v2`, bridge) |
| `src/HesaiLidar_ROS_2.0/` | Driver lidar PandarXT-16 |
| `src/unitree_d435i/` | Caméra / modèles liés RealSense |
| `src/go2_mapping/` | Mapping (hors chemin démo pick nominal) |
| `scripts/` | `env_foxy.sh`, hotspot / Wi‑Fi, CycloneDDS, helpers |
| `models/` | Poids YOLO / engine TRT (souvent gitignorés s’ils sont gros) |
| `setup.bash` | Overlay + CycloneDDS eth0 |

---

## Architecture (résumé)

```
PC (lidar_dog, Jazzy)          Wi‑Fi          Jetson (ce repo, Foxy)
─────────────────────          ─────          ──────────────────────
GUI path/estop/heartbeat  ←→  :5005/:5006     path_follower
perception / pick_trigger ←→  :5010/:5011     approach_pick + D1
dets / preview            ←   :5016/:5007     edge_vision (TRT)
obstacles                 ←   :5012/:5013     obstacle_node (Hesai)
```

Lidar Hesai : sous-réseau robot **`192.168.123.x`** (ex. lidar `.20` ↔ Jetson eth0 `.18`), distinct du Wi‑Fi PC↔Jetson.

### Ports UDP utiles

| Port | Sens | Usage |
|------|------|--------|
| 5005 | → PC | odom / miroir |
| 5006 | ← PC | path, heartbeat, estop |
| 5007 | → PC | preview JPEG (léger en edge) |
| 5010 / 5011 | ↔ PC | commandes pick / status |
| 5012 / 5013 | → PC | obstacles (+ UI) |
| 5015 | ← PC | teleop / zero estop |
| 5016 | → PC | détections 3D |

---

## Prérequis

- Jetson Orin (NX) sur le Go2, **ROS 2 Foxy**
- CycloneDDS workspace (`~/cyclonedds_ws`) — **ne pas** laisser `/usr/local/lib` devant les libs Cyclone du workspace (`env_foxy.sh`)
- TensorRT 8.x + engine / poids TACO YOLOv8s (imgsz 960) sous `~/pfe_ws/models/`
- Driver Hesai, SDK Unitree (sport), stack D1 (`d1 serve`)
- PC pair avec [`lidar_dog`](https://github.com/Tristoun/lidar_dog) sur le même réseau

---

## Réseau

Deux modes courants :

| Mode | Jetson | PC (ex.) |
|------|--------|----------|
| Hotspot Jetson `go2_wifi` (démo) | `10.42.0.1` | `10.42.0.199` |
| Wi‑Fi lab | ex. `192.168.23.251` | ex. `192.168.23.74` |

À aligner partout : `pc_ip` / `status_host` / `gui_host` dans `robot.launch.py`, et côté PC `ROBOT_IP` + `cyclonedds_wifi_host.xml`.

Helpers : `scripts/setup_hotspot.sh`, `scripts/setup_wifi.sh`, `scripts/apply_network.sh`.

---

## Install / build (Jetson)

```bash
git clone https://github.com/Tristoun/unitree_go2_cleaner.git ~/pfe_ws
cd ~/pfe_ws

source /opt/ros/foxy/setup.bash
# préférer :
source ~/pfe_ws/scripts/env_foxy.sh

colcon build --symlink-install
# packages utiles : go2_bringup go2_camera_bridge go2_obstacles
#                   go2_patrol_control go2_pick …
```

Placer le modèle / engine TRT :

```text
~/pfe_ws/models/taco_yolov8s.pt
~/pfe_ws/models/taco_yolov8s_fp16.engine   # recommandé pour la perf
~/pfe_ws/models/names.json                 # si requis par edge_vision
```

---

## Lancement

```bash
source ~/pfe_ws/scripts/env_foxy.sh
source ~/pfe_ws/install/setup.bash

ros2 launch go2_bringup robot.launch.py
```

Flags typiques (voir tête de `robot.launch.py`) :

```bash
ros2 launch go2_bringup robot.launch.py enable_pick:=false
ros2 launch go2_bringup robot.launch.py enable_edge_vision:=false enable_camera:=true
```

Defaults actuels (démo) : **edge vision ON**, camera bridge legacy OFF, lidar / obstacles / patrol / pick / D1 ON.

Ensuite sur le PC : perception + GUI (`lidar_dog`).

---

## Ordre démo

1. Chien ON, réseau OK (`ping` Jetson depuis le PC)
2. **Jetson** : `robot.launch.py` (ce repo)
3. **PC** : `source …/lidar_dog/setup.zsh` → `go2_perception`
4. GUI `lidar_viewer` : listening, zone, envoyer le chemin

---

## Points d’attention

- **ESTOP** : StandDown + reset bras ; watchdog si plus de heartbeat GUI (~3 s).
- **Pick** : exécution ici ; décision / verify / CSV sur le PC.
- Sync code PC↔Jetson **manuelle** (rsync/scp) — ce n’est pas un monorepo.
- Batterie limitée ; rebuild engine TRT long si absent.
- Prototype labo — pas une stack outdoor production.

Détail ports, boucles métier, limites :  
[`KIT_TRANSMISSION.md`](https://github.com/Tristoun/lidar_dog/blob/main/KIT_TRANSMISSION.md) dans `lidar_dog`.

---

## Lien avec le dépôt host

| Repo | Machine | ROS |
|------|---------|-----|
| **unitree_go2_cleaner** (ici) | Jetson | Foxy |
| [lidar_dog](https://github.com/Tristoun/lidar_dog) | PC | Jazzy |
