# 🧪 Procédure de test BeeWare — après-midi de tests

Objectif de la séance, dans l'ordre :
1. **Banc sans hélices** : vérifier que tout démarre, que les données Pixhawk arrivent bien rangées, que les manches vont dans le bon sens.
2. **Vol réel, mode `manual`** : gaz manuel, translation stabilisée (maintien au relâchement), régler `hover_thrust`.
3. **Passage en Offboard PX4, mode `hold`** : le drone garde exactement son altitude et fait du sur-place.
4. **Mode `auto`** : dès que le marqueur ArUco (3 cm) est vu à 3 m, le drone le suit pour le garder à 3 m.

> ⚠️ **Sécurité** : chaque étape a un critère « STOP » — si le critère n'est pas rempli, on ne passe pas à la suivante. Hélices retirées tant qu'on n'est pas à l'étape 2. Un switch de mode PX4 sur « Stabilized/Position » doit rester accessible à tout moment.

---

## 0. Préparation (avant d'allumer quoi que ce soit)

```bash
ssh martin@barrypi.local
cd ~/BeeWare-Project/ros2_ws
colcon build --symlink-install
source install/setup.bash        # ou : source ~/BeeWare-Project/ros2_ws/source_beeware.sh
```

Vérifier que les services tournent :
```bash
sudo systemctl status mavlink-router        # active (running)
sudo systemctl status micro-xrce-agent      # active (running)
```

Vérifier la caméra (doit afficher « Caméra prête ») — le détecteur tourne dans le launch, sinon :
```bash
/usr/bin/python3 ~/BeeWare-Project/ros2_ws/src/beeware_vision/beeware_vision/aruco_detector.py &
```

Marqueur ArUco imprimé à l'échelle 100 % (3 cm de côté, hors marge blanche) :
```bash
/usr/bin/python3 src/beeware_vision/beeware_vision/generate_aruco.py --id 0 --size-cm 3 --dpi 300 --out /tmp/aruco_id0.png
# imprimer, mesurer au pied à coulisse : 3,0 cm
```

---

## 1. Banc d'essai SANS hélices — tout démarre et les données arrivent

Terminal 1 (sur la Pi) :
```bash
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true mode:=manual record:=true
```
`record:=true` enregistre automatiquement un bag compressé dans `~/BeeWare-Project/logs/bag_<date>` (pour rejouer après).

Terminal 2 (SSH) — le dashboard temps réel :
```bash
bash ~/BeeWare-Project/ros2_ws/scripts/monitor.sh
# ou simplement : ros2 topic echo /beeware/dashboard
```

**Critères OK (sinon STOP)** :
- [ ] `ros2 topic list | grep beeware` montre `/beeware/mavlink/*`, `/beeware/rc/channels`, `/beeware/dashboard`, `/beeware/control/debug`, `/beeware/vision/aruco_target`
- [ ] `ros2 topic hz /beeware/mavlink/heartbeat` ≈ 1 Hz ; `.../attitude` ≈ 30 Hz ; `.../local_position_ned` ≈ 20 Hz
- [ ] Le dashboard affiche `battery.V`, `gps.fix`, `link.messages_per_s > 50`
- [ ] `ros2 topic echo /beeware/control/debug` publie à ~10 Hz
- [ ] `ros2 topic echo /beeware/vision/aruco_target` publie (`visible: false` si pas de marqueur devant)

Vérifier les manches (bouger chaque stick, regarder `/beeware/control/debug` → champ `sticks`) :
- [ ] manche droit horizontal → `sticks[0]` (roll) varie dans le bon sens (droite = positif, configurable `rc_invert_roll`)
- [ ] manche droit vertical → `sticks[1]` (pitch) (avant = négatif en mode 2 selon config)
- [ ] manche gauche vertical → `sticks[2]` (thr) de 0 à 1, **reste où on le lâche** (gaz direct)
- [ ] manche gauche horizontal → `sticks[3]` (yaw)

Vérifier les setpoints envoyés à PX4 :
```bash
ros2 topic echo /fmu/in/vehicle_rates_setpoint   # doit publier à 50 Hz
ros2 topic echo /fmu/in/offboard_control_mode
ros2 topic hz /fmu/in/vehicle_rates_setpoint      # ~50 Hz
```
- [ ] fréquence ≈ 50 Hz (**obligatoire** : PX4 exige ≥ 2 Hz, et le flux doit tourner **≥ 1 s avant** de passer en Offboard)

**Si un topic /fmu/out/* est vide** : vérifier `micro-xrce-agent` et `mavlink-router` (étape 0), et que `SER_TEL2_BAUD=921600` dans PX4.

---

## 2. Vol réel — mode `manual` (gaz manuel + translation stabilisée)

⚠️ **Hélices montées, drone attaché ou tenu à la main pour le réglage du hover.**

Passer en vol réel et armer en mode PX4 Stabilized/Position (switch RC ou QGC) :
```bash
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=false mode:=manual
ros2 run beeware_link mavlink_cli -- arm
```

### 2a. Régler `hover_thrust` (gaz manuel)
- Monter le manche de gaz progressivement jusqu'à ce que le drone soit « léger » (prêt à décoller mais tenu).
- Noter la valeur du gaz : `ros2 topic echo /beeware/control/debug` → `thrust_up` (ou `sticks[2]`).
- Poser :
```bash
ros2 param set /flight_controller_node hover_thrust <valeur_notée>
```
- Pour XING2 2755KV + 4" sur 4S avec ~0.8-1 kg : attendre ~**0.20-0.35**. Ne PAS laisser 0.60.

### 2b. Vérifier la translation stabilisée
- Décoller en manuel, monter à ~2-3 m.
- **Relâcher le manche droit** → le drone doit **se figer sur place** (maintien de position).
- [ ] `ros2 topic echo /fmu/out/vehicle_local_position` → `xy_valid: true` (sinon pas de maintien possible — il faut GPS ou flux optique)
- [ ] Le drone ne dérive pas de plus de ~1 m en 10 s sans vent.
- Bouger le manche droit → le drone part dans la direction du manche, puis se fige au relâchement.
- Lacet (manche gauche horizontal) → tourne ; relâché → garde le cap.

**Si le drone dérive au relâchement** : `xy_valid` false → GPS pas de fix ou pas de flux optique. Voir `docs/qgc_setup.md` section 7.

---

## 3. Passage en Offboard — mode `hold` (altitude figée + sur-place)

> Le nœud ROS publie déjà ses setpoints à 50 Hz depuis le début. PX4 accepte le switch en Offboard **immédiatement** (le flux tourne depuis > 1 s).

1. En vol manuel stable à l'altitude voulue (ex: 2 m), gaz manuel proche de `hover_thrust`.
2. Passer PX4 en **Offboard** (switch RC mode 3, ou QGC, ou `ros2 run beeware_link mavlink_cli -- mode offboard`).
3. Dans ROS, demander le mode `hold` :
```bash
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'hold'}" --once
```

**Critères OK (sinon STOP, repasser en manuel)** :
- [ ] `ros2 topic echo /beeware/control/debug` → `mode: hold`, `offboard: true`, `armed: true`
- [ ] Le drone **garde exactement la même altitude** (±20 cm) — le PID altitude maintient le `z` capturé à l'entrée du mode
- [ ] Le drone **fait du sur-place** (dérive < 1 m en 10 s)
- [ ] `thrust_up` dans le debug ≈ `hover_thrust` ± 0.1
- [ ] Aucun à-coup brutal au passage (grâce au lissage `out_alpha`)

**Si le drone monte/descend fort au switch** : `hover_thrust` mal réglé → revenir en manuel, réajuster (étape 2a), réessayer.

Rester en `hold` 20-30 s pour confirmer la stabilité.

---

## 4. Mode `auto` — suivi du marqueur ArUco à 3 m

1. Toujours en Offboard, passer en mode `auto` :
```bash
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'auto'}" --once
```
2. Sans marqueur en vue : le drone reste en **hold** (sur-place, même altitude).
   - [ ] debug → `mode: auto`, `tracking: false`
3. Placer le marqueur ArUco (3 cm) à **3 m** devant le drone, bien éclairé, à hauteur de caméra :
```bash
ros2 topic echo /beeware/vision/aruco_target
# attendu : visible: true, id: 0, distance_m ≈ 3.0, side_px ≈ 17
```
   - [ ] `visible: true`, `distance_m` entre 2 et 4, `side_px` ≥ 8
   - Si `visible: false` : éclairer le marqueur, vérifier l'impression (3,0 cm), la mise au point de l'objectif (visser/dévisser le C/CS-mount), `min_marker_px` dans `camera.json`.
4. Dès que le marqueur est vu :
   - [ ] debug → `tracking: true`, le drone avance/recule pour garder `target_distance_m` = 3.0 m
   - [ ] Le drone pivote (yaw) pour centrer le marqueur dans l'image (`err_x_norm` → 0)
   - [ ] L'altitude reste maintenue (PID baro sur le z d'entrée + trim `err_y_norm`)
5. Éloigner le marqueur à 5 m → le drone avance pour revenir à 3 m. Rapprocher à 1 m → recule.
6. **Override pilote** : bouger le manche droit ou le lacet > 30 % → retour automatique en `manual`.
   - [ ] debug → `mode: manual` après le mouvement de manche
7. Marqueur retiré du champ → après `watchdog_vision_s` (0.4 s), retour en hold sur place.
   - [ ] debug → `tracking: false`, le drone se fige

---

## 5. Fin de séance — ranger les données

```bash
# Le bag est déjà enregistré si record:=true (sinon : Ctrl-C du launch, ou lancer à la main)
bash ~/BeeWare-Project/ros2_ws/scripts/record_bag.sh        # enregistrement manuel
ls ~/BeeWare-Project/logs/
ros2 bag info ~/BeeWare-Project/logs/bag_<date>              # voir le contenu
ros2 bag play ~/BeeWare-Project/logs/bag_<date>              # rejouer (dans un autre terminal)

# Sur le PC, copier les logs pour analyse :
#   scp -r martin@barrypi.local:~/BeeWare-Project/logs ./logs_drone
```

Dashboard temps réel à tout moment en SSH :
```bash
bash ~/BeeWare-Project/ros2_ws/scripts/monitor.sh
# ou : ros2 topic echo /beeware/dashboard
```

---

## 🔴 Checklist STOP (repasser en manuel / poser si un de ces cas)

| Symptôme | Cause probable | Action |
|---|---|---|
| `offboard: false` alors que switch sur Offboard | setpoints pas reçus par PX4 (< 2 Hz ou pas depuis assez longtemps) | vérifier `ros2 topic hz /fmu/in/vehicle_rates_setpoint` ≈ 50, relancer le launch, attendre 2 s, re-switch |
| Drone monte/descend fort au switch offboard | `hover_thrust` mal réglé | repasser manuel, réajuster hover (étape 2a) |
| Dérive horizontale au relâchement du manche | `xy_valid: false` | GPS/flow optique requis, voir qgc_setup.md §7 |
| Oscillations rapides (vibrations) | `att_kp` trop haut ou hélices déséquilibrées | baisser `att_kp` de 30 %, ajouter `att_kd` |
| Marqueur jamais visible | éclairage / taille / focus | voir étape 4 |
| Perte du flux setpoints > 1 s | nœud ROS mort | failsafe PX4 (`COM_OF_LOSS_T`) : le drone fait ce qui est réglé dans QGC (Land/Position) |

---

## Commandes rapides (à garder sous la main)

```bash
# Changer de mode ROS (pendant que le launch tourne)
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'manual'}" --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'hold'}"   --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'auto'}"   --once
ros2 topic pub /beeware/mode_command std_msgs/msg/String "{data: 'off'}"    --once

# Commandes PX4
ros2 run beeware_link mavlink_cli -- arm
ros2 run beeware_link mavlink_cli -- disarm
ros2 run beeware_link mavlink_cli -- mode offboard     # ou stabilized, posctl, rtl, land

# Voir
ros2 topic echo /beeware/dashboard                     # TOUT en temps réel
ros2 topic echo /beeware/control/debug                 # état interne pilotage
ros2 topic echo /beeware/vision/aruco_target           # cible ArUco
ros2 topic echo /fmu/out/vehicle_local_position        # position + valid flags
ros2 topic hz /fmu/in/vehicle_rates_setpoint           # vérifier les 50 Hz

# Réglages à chaud
ros2 param set /flight_controller_node hover_thrust 0.28
ros2 param set /flight_controller_node att_kp 2.5
ros2 param set /flight_controller_node target_distance_m 3.0
ros2 param dump /flight_controller_node > ~/reglages_$(date +%H%M).yaml
```
