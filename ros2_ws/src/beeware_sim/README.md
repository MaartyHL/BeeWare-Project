# beeware_sim — Simulation Gazebo Classic du drone BeeWare

Permet de tester **sans matériel** la chaîne complète : `flight_controller_node`
(reçoit de faux topics PX4 `/fmu/out/*`, publie ses setpoints sur
`/fmu/in/vehicle_rates_setpoint`) + détection ArUco sur caméra virtuelle
(publie `/beeware/vision/aruco_target`, exactement comme sur le vrai drone).

## Prérequis (Ubuntu, ROS 2 Humble)

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-px4-msgs \
                 ros-humble-cv-bridge ros-humble-xacro \
                 ros-humble-robot-state-publisher python3-opencv
```

## Lancer la simulation

```bash
cd ~/BeeWare-Project/ros2_ws
colcon build --packages-select beeware_sim
source install/setup.bash
ros2 launch beeware_sim sim.launch.py
```

Dans un autre terminal, le suivi ArUco avec le vrai contrôleur :

```bash
ros2 launch beeware_bringup control.launch.py
ros2 topic pub /beeware/mode_command std_msgs/String "{data: 'auto'}" -1
ros2 topic echo /beeware/vision/aruco_target
```

Le marqueur ArUco (20×20 cm, ID 0) est à **2 m devant** le drone au spawn.

## Ton modèle 3D (depuis Windows)

1. Exporte le châssis en **STL** (idéalement en **mètres** ; sinon en mm et
   laisse `mesh_scale = 0.001` dans `urdf/drone.urdf.xacro`).
2. Copie-le dans `ros2_ws/src/beeware_sim/meshes/chassis.stl`.
3. `git add -A && git commit && git push` → `git pull` sur Ubuntu, rebuild,
   relance. Aucun autre réglage nécessaire (l'URDF référence
   `package://beeware_sim/meshes/chassis.stl`).

## Force des moteurs

Dans `urdf/drone.urdf.xacro`, plugin `multirotor` :

| Paramètre | Rôle |
|---|---|
| `maxThrustPerMotor` | **Poussée max d'un moteur en newtons** (commande = 1). Ex. 15 N |
| `yawMoment` | Bras de levier du couple de réaction de l'hélice (m) |
| `timeConstant` | Constante de temps de montée en régime du moteur (s) |

Poussée réelle par moteur : `f = speed² · maxThrustPerMotor`, où `speed`
poursuit la commande 0..1. **Hover** : commande = `sqrt(m·g / (4·maxThrust))`.
Ex. 1,2 kg avec 15 N/moteur → hover ≈ `sqrt(1.2·9.81/60)` ≈ **0.44**.

Le mélangeur (rates → 4 commandes) est dans `sim_bridge_node.py`
(paramètres `roll_gain`, `pitch_gain`, `yaw_gain` — inverser les signes si le
drone réagit à l'envers dans Gazebo).

## Architecture

```
Gazebo Classic
 ├─ libbeeware_multirotor_plugin.so  poussée/couples <- /beeware_sim/motor_i/command
 ├─ libgazebo_ros_p3d.so             /beeware_sim/odom (ground truth ENU)
 └─ libgazebo_ros_camera.so          /beeware_sim/camera/image_raw
                │
sim_bridge_node.py  rates PX4 -> moteurs ; odom ENU -> /fmu/out NED ;
                │       image -> ArUco -> /beeware/vision/aruco_target
                ▼
   flight_controller_node (beeware_control, inchangé)
```
