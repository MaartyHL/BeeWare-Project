# 🐝 BeeWare Project

> **Drone autonome de détection et de suivi de frelons asiatiques par fusion audio-visuelle.**  
> Projet Robotique ROB4.

---

## 🚁 Spécifications Matérielles

| Composant | Modèle / Spécification | Rôle |
|---|---|---|
| **Châssis** | Quadcopter custom en impression 3D | Structure porteuse |
| **Contrôleur de vol** | Pixhawk 2.4.8 | Bas-niveau (stabilisation, EKF de vol, moteurs) |
| **Ordinateur de bord** | Raspberry Pi 5 | Haut-niveau (ROS 2, fusion de capteurs, navigation) |
| **Accélérateur IA** | *(optionnel)* AI HAT+ Hailo-8L 13 TOPS — voir `ros2_ws/docs/ai_embarked.md` : un YOLO-nano INT8 tourne déjà à ~30 FPS sur le CPU seul | Inférence temps réel sur modèles de détection |
| **Caméra** | Global Shutter (Avant) | Perception visuelle, détection d'obstacles / cibles rapides |
| **Propulsion** | 4× iFlight XING2 2755KV + hélices 4" + ESC 4-en-1 70A | Motorisation (hover_thrust ~0.20-0.35 en 4S) |
| **Alimentation** | Power Module (Pixhawk/ESC) + Buck 5V (RPi 5) | Distribution électrique |
| **Communication** | Liaison série UART (Pixhawk TELEM <-> RPi 5 GPIO) | Télémétrie MAVLink / Micro-XRCE-DDS |

---

## 📂 Organisation du Répertoire

```text
BeeWare Project/
├── ros2_ws/             # Espace de travail ROS 2 embarqué
│   └── src/             # Packages ROS 2 (bringup, control, vision, audio)
├── ai/                  # Datasets, scripts d'entraînement et modèles compilés (.hef)
├── hardware/            # CAO 3D (STEP), impressions (.stl), schémas et paramètres de vol
├── design/              # Direction artistique, logos, visuels et photos du drone
├── Reports/             # Rapports d'avancement académiques ROB4
└── docs/                # Documentation technique et procédures d'installation
```

---

## 🛠️ Démarrage Rapide

### Connexion à la Raspberry Pi 5 en SSH
```bash
ssh martin@barrypi.local
```

### Développement à distance avec VS Code
Installez l'extension **Remote - SSH** (`ms-vscode-remote.remote-ssh`) dans VS Code :
1. `Ctrl+Shift+P` -> `Remote-SSH: Connect to Host...`
2. Entrez `martin@barrypi.local`
3. Ouvrez le dossier `/home/martin/BeeWare-Project/ros2_ws` sur la Pi.

### Build du workspace ROS 2 (sur la Pi, dans l'environnement ROS 2 Humble)
```bash
cd ~/BeeWare-Project/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Lancer le vol automatique (banc d'essai d'abord, sans hélices)
Tout en une fois (vision incluse, dashboard + bag d'enregistrement optionnel) :
```bash
# Banc sans hélices :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true mode:=manual record:=true
# Vol réel, gaz manuel :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=manual
# Offboard sur-place (altitude figée) :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=hold
# Offboard + suivi ArUco quand le marqueur est vu :
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=auto
```

### Modes de vol (topic `/beeware/mode_command`)
- `manual` : RC assistée — gaz direct (manche gauche vertical, non centré),
  translation au manche droit avec **maintien de position au relâchement**,
  lacet au manche gauche horizontal avec maintien de cap.
- `hold` : **offboard sur-place** — position/altitude/cap figés à l'entrée du
  mode : le drone garde exactement la même altitude et fait du sur-place.
- `auto` : `hold` tant que le marqueur ArUco (3 cm) n'est pas vu, puis **suivi
  à 3 m** (`target_distance_m`) : PID distance + centrage image + altitude baro.
  Marqueur perdu → retour en `hold` sur place. Bouger le manche → retour manual.
- `off` : arrête l'Offboard, la RC reprend la main.

Mode courant lisible sur `/beeware/mode`, état interne sur `/beeware/control/debug`,
**toutes les données du drone en temps réel sur `/beeware/dashboard`** (voir en SSH :
`ros2 topic echo /beeware/dashboard` ou `bash ros2_ws/scripts/monitor.sh`).

```bash
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'manual'}" --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'hold'}" --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'auto'}" --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'off'}" --once
```

> 📋 **Procédure de test complète étape par étape** : `ros2_ws/docs/test_procedure.md`

### Surveiller le nœud
```bash
ros2 topic echo /fmu/in/vehicle_rates_setpoint
ros2 topic echo /fmu/out/vehicle_local_position
ros2 topic echo /fmu/out/vehicle_status
```

> Les gains PID de départ sont dans `ros2_ws/src/beeware_control/config/control.yaml` :
> à régler sur banc d'essai (sans hélices), puis en vol attaché, avant tout vol libre.
> Réglages QGroundControl (failsafes, modes de vol, tuning PX4) : `ros2_ws/docs/qgc_setup.md`.
