# BeeWare — ros2_ws (workspace ROS 2 embarqué, Raspberry Pi 5)

Architecture générale (tout est sur la Pi, la Pixhawk 2.4.8 est reliée en UART) :

```
Pixhawk 2.4.8  --UART /dev/ttyAMA0 @921600-->  mavlink-router  (service systemd)
                                                        |-- UDP :14660 --> MicroXRCEAgent --> topics /fmu/* (micro-ROS)
                                                        |-- UDP :14661 --> beeware_link/mavlink_bridge_node --> /beeware/mavlink/* + /beeware/rc/channels
Caméra IMX296 --picamera2--> aruco_detector.py (Python système)
                                                        |-- UDP :9876 --> vision_bridge_node --> /beeware/vision/aruco_target
                                                        |-- UDP :9877 --> vision_bridge_node --> /beeware/camera/image_compressed
                                                        \-- MJPEG :5000 --> navigateur (via tunnel SSH)
flight_controller_node (PID) --/fmu/in/*--> MicroXRCEAgent --> Pixhawk (offboard body-rate)
```

## Packages

| Package | Rôle |
|---|---|
| `beeware_msgs` | Messages du projet : `ArucoTarget`, `RcChannels` |
| `beeware_link` | Pont MAVLink complet UART→ROS (`/beeware/mavlink/<message>` en JSON, RC typé) + CLI de commandes (arm, mode, streams) |
| `beeware_control` | Pilotage : `flight_controller_node` (modes `manual`/`auto`/`off`, PID), lois de commande pures dans `control_laws.py`, `pid.py` |
| `beeware_vision` | `aruco_detector.py` (Python système, picamera2 + distance calibrée), `vision_bridge_node` (UDP→ROS), `calibrate_camera.py`, `generate_aruco.py` |
| `beeware_bringup` | Launchs : `beeaware.launch.py` (tout), `link.launch.py`, `vision.launch.py`, `control.launch.py` |

## Installation (une fois, sur la Pi)

```bash
ssh martin@barrypi.local
# environnement ROS 2 déjà actif via ~/.bashrc
bash ~/BeeWare-Project/ros2_ws/scripts/install_deps.sh     # pymavlink, sensor_msgs, picamera2...
sudo bash ~/BeeWare-Project/ros2_ws/scripts/setup_link.sh  # mavlink-router + systemd (UART)
cd ~/BeeWare-Project/ros2_ws && colcon build --symlink-install
source ~/BeeWare-Project/ros2_ws/source_beeware.sh
```

## Lancer le drone

```bash
# Tout en une fois (banc d'essai d'abord, SANS hélices), avec enregistrement bag :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true mode:=manual record:=true

# Vol réel, gaz manuel :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=manual

# Offboard sur-place (altitude figée à l'entrée du mode) :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=hold

# Offboard + suivi du marqueur ArUco (3 cm à 3 m) dès qu'il est visible :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=auto
```

Changer de mode en vol (laisser tourner le launch) :
```bash
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'manual'}" --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'hold'}"   --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'auto'}"   --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'off'}"    --once   # rend la main à la RC
```

> 📋 Procédure de test détaillée (banc → vol → offboard hold → auto ArUco) : `docs/test_procedure.md`

## Dashboard temps réel + logs (SSH)

```bash
# Toutes les données du drone en UN topic JSON, rafraîchi à 5 Hz :
ros2 topic echo /beeware/dashboard
# ou le script qui boucle :
bash ~/BeeWare-Project/ros2_ws/scripts/monitor.sh

# Enregistrer un bag compressé (zstd) dans ~/BeeWare-Project/logs/ :
bash ~/BeeWare-Project/ros2_ws/scripts/record_bag.sh          # sans vidéo
bash ~/BeeWare-Project/ros2_ws/scripts/record_bag.sh --video  # + images caméra
# ou automatiquement au lancement :  ... record:=true
ros2 bag info ~/BeeWare-Project/logs/bag_<date>
ros2 bag play ~/BeeWare-Project/logs/bag_<date>
```

Commandes MAVLink vers la Pixhawk (arm, modes PX4, streams) :
```bash
ros2 run beeware_link mavlink_cli -- arm
ros2 run beeware_link mavlink_cli -- mode offboard     # ou stabilized, posctl, rtl, land...
ros2 run beeware_link mavlink_cli -- stream ATTITUDE 50
```

## Voir toutes les données de la Pixhawk (bien rangées)

```bash
ros2 topic list | grep beeware/mavlink        # un topic JSON par type de message MAVLink
ros2 topic echo /beeware/mavlink/attitude
ros2 topic echo /beeware/mavlink/gps_raw_int
ros2 topic echo /beeware/rc/channels          # canaux RC bruts (PWM)
ros2 topic echo /beeware/link/status          # débits et stats du pont
ros2 topic echo /beeware/control/debug        # état interne du pilotage (réglage PID)
```

## Vidéo en direct sur le PC (SSH) + ROS

```bash
# Tunnel SSH vers le stream MJPEG de la Pi :
ssh -L 5000:localhost:5000 martin@barrypi.local
# puis ouvrir dans le navigateur : http://localhost:5000

# QGroundControl via le routeur MAVLink :
ssh -L 5760:localhost:5760 martin@barrypi.local   # puis TCP 127.0.0.1:5760 dans QGC

# Image ROS (depuis un autre terminal, ROS 2 sur le PC ou la Pi) :
ros2 run image_tools showimage /beeware/camera/image_compressed
ros2 bag record /beeware/camera/image_compressed   # enregistre la vidéo dans un bag
```

## Régler le drone (tous les paramètres)

Tout est dans `src/beeware_control/config/control.yaml` (et `src/beeware_link/config/link.yaml`,
`src/beeware_vision/config/camera.json`), très commenté. Pendant le vol, modification à chaud :

```bash
ros2 param list /flight_controller_node
ros2 param get /flight_controller_node hover_thrust
ros2 param set /flight_controller_node att_kp 3.5        # gain PID assiette, effet immédiat
ros2 param set /flight_controller_node target_distance_m 2.5
ros2 param dump /flight_controller_node > backup.yaml     # sauvegarde
```

Voir `docs/controle.md` pour la procédure de réglage (banc → vol attaché → vol libre).

## Suivi ArUco 3 cm à 3 m

```bash
# 1. Générer et imprimer le marqueur (3 cm de côté, échelle 100 %) :
/usr/bin/python3 src/beeware_vision/beeware_vision/generate_aruco.py --id 0 --size-cm 3 --out aruco_id0.png
# 2. Calibrer la focale de la caméra (marqueur à 3 m, taille connue 3 cm) :
/usr/bin/python3 src/beeware_vision/beeware_vision/calibrate_camera.py --distance-m 3.0 --size-m 0.03
#    -> écrit focal_px dans src/beeware_vision/config/camera.json
# 3. Lancer en mode auto (suivi ArUco) :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=auto
ros2 topic echo /beeware/vision/aruco_target   # distance_m, err_x_norm, err_y_norm...
```

Distance estimée : `distance_m = focal_px * 0.03 / side_px` (3 cm à 3 m ≈ 17 px en 1456x1088 avec focale ~1740 px).

## Docs détaillées

- `docs/link.md` — la liaison UART complète (mavlink-router, topics MAVLink, commandes)
- `docs/controle.md` — modes de vol, cascade PID, procédure de réglage des gains
- `docs/vision.md` — caméra, calibration, marqueur, topics vision
- `docs/ssh_video.md` — SSH, tunnels, vidéo, QGroundControl, ros2 depuis le PC
