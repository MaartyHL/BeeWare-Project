# CONTEXT.md — Projet BeeWare (drone de suivi de frelons asiatiques)

> Ce fichier est la source de vérité du projet. Toute session (IA ou humain) doit le lire
> avant de travailler. Ne jamais repartir de zéro : l'historique git + ce fichier suffisent.

## 1. Objectif du projet

Drone autonome qui **suit un marqueur ArUco** (pose 3D connue) :
- Si le marqueur est **visible** : le drone se maintient à **3 m** du marqueur.
- Si le marqueur est **absent du champ de vision** : le drone **hover** (altitude fixe, immobile).
- **Deux modes de vol** :
  1. **Mode MANUEL** : pilotage direct à la télécommande via la Pixhawk. Drone stabilisé
     (attitude auto-centrée), gaz gérés manuellement (stick non centré au repos).
  2. **Mode OFFBOARD** : 100 % autonome, géré par la Raspberry Pi 5 (caméra + calcul + envoi
     des consignes à la Pixhawk).
- **Retour vidéo temps réel** sur l'ordinateur du pilote.
- **PID et variables de comportement facilement accessibles** (fichier de config dédié).

## 2. Matériel

| Élément | Détail |
|---|---|
| Drone | Châssis "Barry" (CAO dans `design/`, ignoré par git) |
| FC | Pixhawk, firmware **PX4**, pilotée aussi depuis **QGroundControl (QGC)** |
| Ordinateur embarqué | **Raspberry Pi 5 "barrypi"** (login `martin`) — gère caméra + OFFBOARD + vidéo |
| Lien Pi ↔ Pixhawk | UART **TELEM2** ↔ GPIO : TX→GPIO15(RX), RX→GPIO14(TX), GND commun. `/dev/ttyAMA0` = `/dev/serial0`, **921600 8N1** |
| Caméra | **Pi Global Shutter Camera (capteur Sony IMX296)** : 1440x1080, diagonale CMOS 6,3 mm, objectif **C-mount 3,0 mm F/1.6** |
| Moteurs | 2755 KV |
| ESC | 4-en-1 70 A |
| Radio | Télécommande avec récepteur sur la Pixhawk (un canal doit être assigné au mode **Offboard** dans QGC) |

## 3. Architecture logicielle (décision de conception)

Tout le code from scratch est en Python pur, **sans ROS 2 pour l'instant** (ROS 2 viendra plus
tard, l'ancien code est archivé dans `archive/ros2_ws/`).

```
BeeWare-Project/
├── CONTEXT.md          <- ce fichier (lire en premier)
├── vision/             <- tout ce qui touche à la caméra et à l'ArUco
│   ├── aruco_detector.py   <- classe réutilisable : détection + pose 3D (solvePnP)
│   └── step1_detect.py     <- test : afficher id + taille du marqueur en pixels
├── flight/             <- tout ce qui touche au MAVLink / PX4
│   ├── config.yaml         <- TOUTES les variables de réglage (PID, distances, taux...)
│   ├── link.py             <- connexion série directe /dev/ttyAMA0 921600 (pymavlink)
│   ├── offboard_hover.py   <- OFFBOARD : hover à altitude fixe (marqueur absent)
│   ├── offboard_track.py  <- OFFBOARD : hover + maintien à 3 m du marqueur
│   └── video_stream.py     <- retour vidéo MJPEG sur le PC (HTTP, navigateur/VLC)
├── archive/            <- ancien code (ros2_ws, ai) — ne pas modifier, référence seulement
└── docs/               <- docs diverses
```

### Environnements et bibliothèques (les plus simples possibles)

- **Pi 5** : environnement conda **`ros2_env`** (déjà créé) qui contient `pymavlink` + `pyserial`.
  Ajouter : `pip install opencv-python numpy pyyaml` (et `flask` pour le stream vidéo).
  `picamera2` vient du système (dist-packages), pas de pip.
- **PC (Windows, VS Code)** : édition du code uniquement, pas d'exécution. Git push → `git pull` sur la Pi.
- **QGC** : réglage des paramètres PX4 et des modes de vol (manuel / offboard sur un switch RC).

### Paramètres PX4 déjà en place (vérifiés, ne pas y toucher sans le noter ici)

- `MAV_1_CONFIG = TELEM 2`, `SER_TEL2_BAUD = 921600`, `MAV_PROTO_VER = 2`, `UXRCE_DDS_CFG = Disabled`
- **Ne JAMAIS lancer `mavlink-routerd` à la main** (verrouille `/dev/ttyAMA0`) et ne pas réactiver
  `micro-xrce-agent.service` (c'est lui qui mangeait les trames et cassait le lien série).

## 4. Fonctionnement détaillé du drone

### Mode MANUEL (télécommande)
- Mode PX4 conseillé : **Stabilized** (attitude auto-centrée, gaz manuel) — le plus proche de
  "stabilisé + gaz manuel". Le vrai "position lock + gaz manuel" n'existe pas en mode stock PX4.
- Le pilote gère les gaz ; roll/pitch reviennent à zéro quand les sticks sont relâchés.

### Mode OFFBOARD (autonome, géré par la Pi)
- Ordre **obligatoire** PX4 : stream de setpoints à **30 Hz AVANT** le passage en OFFBOARD et
  l'armement, sinon failsafe.
- Pipeline : caméra → détection ArUco → estimation distance/pose → loi de commande (PID) →
  `SET_POSITION_TARGET_LOCAL_NED` à 30 Hz sur `/dev/ttyAMA0`.
- **Marqueur absent** → setpoint = position courante (hover).
- **Marqueur visible** → setpoint = point à **2 m** du marqueur (suivi de distance ; cible réglable dans `config.yaml`).
- Watchdog : si les setpoints s'interrompent, PX4 repasse en failsafe tout seul.

### Le marqueur — calcul optique (caméra IMX296 + objectif 3,0 mm)

- Capteur 6,3 mm de diagonale (4:3) → largeur ≈ 5,04 mm. Focale 3,0 mm → champ horizontal
  ≈ 80°, soit **f ≈ 858 px** sur les 1440 px de largeur.
- Taille apparente : `px = f × taille_m / distance_m` = `858 × taille / distance`.
- **Spécification actuelle** : ArUco **4x4**, **3 cm** de côté, suivi à **2 m** (fallback : marqueur 5 cm).
  Un 4x4 a besoin d'environ **18–20 px** minimum pour être détecté fiablement.

| Marqueur | Distance | Taille en px (objectif 3 mm) | Verdict |
|---|---|---|---|
| 3 cm (4x4) | 2 m | ≈ 13 px | ❌ insuffisant |
| 5 cm (4x4) | 2 m | ≈ 21 px | ⚠️ limite, instable |
| 3 cm (4x4) | 1 m | ≈ 26 px | ⚠️ acceptable en test |
| 3 cm (4x4) | 2 m, objectif **12 mm** | ≈ 51 px | ✅ confortable |
| 5 cm (4x4) | 2 m, objectif **12 mm** | ≈ 86 px | ✅ très confortable |

- 📌 **Décision** : avec l'objectif 3 mm, le suivi à 2 m n'est pas fiable même avec 5 cm.
  On développe/test à **~1 m**. Pour le vrai 2 m, il faudra un **objectif C-mount ~12 mm**.
- 📏 **Mesures réelles sur la Pi (objectif 3 mm, marqueur 4x4 3 cm)** — `vision/detect.py` :
  - 1 m → `largeur_px ≈ 20` ; 50 cm → `largeur_px ≈ 47`
  - → **focale effective calibrée : f ≈ 700 px** (formule `f = px × d / taille`)
  - → à 2 m : ~10 px, **non détectable** (confirme le besoin du 12 mm pour 2 m)
  - **Formule de distance utilisée ensuite** : `distance_m = f × taille_m / largeur_px` = `700 × 0,03 / largeur_px`

### Retour vidéo
- Stream **MJPEG over HTTP** depuis la Pi (endpoint type `http://barrypi:8000/video`),
  lisible dans un navigateur ou VLC sur le PC (même réseau 172.20.10.x).

## 5. PID et réglages accessibles

- **Tous les gains du code Pi** (vision + contrôle) dans `flight/config.yaml` — une seule
  variable = une ligne, modifiable sans toucher au code.
- **Les PID internes de PX4** (position/vitesse/attitude du multirotor) se règlent dans QGC
  (paramètres `MC_PITCHR_P`, `MC_POS_P`, `MPC_*`...) — ce sont eux qui assurent la stabilité
  "performante" en OFFBOARD, la Pi n'envoie que des setpoints de position.

## 6. Sécurité (règles absolues)

1. **Hélices démontées** pour tous les tests au banc ; drone calé, zone dégagée.
2. Avant tout test série sur la Pi : `pgrep -a mavlink-routerd; pgrep -a MicroXRCEAgent` → aucun résultat attendu.
3. Erreur pyserial « device reports readiness to read but returned no data » = un autre processus lit le port.
4. Setpoints OFFBOARD toujours à ≥ 20 Hz, envoyés avant l'armement.
5. Un switch RC doit permettre de **revenir en manuel instantanément**.

## 7. Feuille de route (étapes, dans l'ordre)

1. ✅ Lien série Pi↔Pixhawk réparé et vérifié (HEARTBEAT reçu, ~1666 msg/5 s)
2. ✅ Vision : `vision/detect.py` — caméra + détection ArUco 4x4 + taille en pixels (PC webcam OK, Pi OK)
3. ✅ Vision : distance estimée par taille apparente `d = f × taille / px` — **validé sur Pi** : 1 m → 1.0, 50 cm → 0.5 (f=700 px, marqueur 3 cm)
4. ✅ Flight : `flight/link.py` — connexion directe + heartbeat onboard (sysid=1 OK)
   - `flight/offboard_hover.py` — hover OFFBOARD infini, cible figée à chaque entrée OFFBOARD,
     ré-entrées multiples, attente sans timeout (pilote décolle d'abord en manuel)
   - `flight/logger.py` — **log MAVLink** : démarre à l'armement, stop au désarmement,
     fichiers dans `logs/`, garde les 5 derniers. ⚠ port série exclusif : ne pas lancer en même
     temps que offboard_hover.py (le log y sera intégré plus tard)
   - À faire : connexion `/dev/ttyAMA0` 921600 (env conda `ros2_env`), `heartbeat_send(6,8,0,0,4,3)`,
     boucle `recv_match` qui affiche le HEARTBEAT de la Pixhawk (custom_mode + armé).
   - Avant chaque test série : `pgrep -a mavlink-routerd; pgrep -a MicroXRCEAgent` → rien.
5. ✅ Flight : `flight/offboard_hover.py` — hover OFFBOARD infini, cible figée à chaque entrée (ré-entrées), attente sans timeout
6. ⬜ Flight : `flight/config.yaml` — toutes les variables de réglage centralisées
7. ✅ Vision : `vision/aruco_stream.py` — détection pleine résolution + distance + stream annoté
   (contour vert) sur `http://172.20.10.6:8000/`. Marqueur actuel : **4x4, 11 cm**.
8. ⬜ **Pose 3D du marqueur (solvePnP)** dans `aruco_stream.py` : matrice caméra K (f=700, centre
   W/2,H/2), tvec/rvec → distance + position 3D du marqueur dans le repère caméra. **EN COURS**
9. ⬜ **VISION_POSITION_ESTIMATE → PX4 (remplace le GPS en intérieur)** : convertir la pose
   caméra → repère drone NED (origine = marqueur), envoyer à 30 Hz → PX4 a une position valide
   → OFFBOARD accepté indoor (params EKF2_EV_* : vision comme source externe).
10. ✅ `flight/main.py` — **programme unique** (MAVLink + vision ArUco + stream :8000 + logs + OFFBOARD),
    lancé au boot via `flight/beeware-flight.service` (à installer sur la Pi avec systemctl).
    Anciens codes de dev déplacés dans `archive/old_dev/`. `flight/offboard_vision.py` gardé comme référence testée.
8. ⬜ Vision+Flight : `flight/offboard_track.py` — suivi à 3 m du marqueur 2 cm
9. ⬜ Intégration finale + tests en vol (hélices d'abord démontées, puis essai court)
10. ⬜ **ROS 2 (objectif pédagogique)** : reprendre la logique qui marche (vision + offboard)
    et la découper en nodes ROS 2 (vision_node → topic /aruco, control_node → MAVLink, launch file).
    Ancien code ROS 2 de référence dans `archive/ros2_ws/`. Le cœur reste en Python pur tant que ça vole.

## 8. Commandes de survie (Pi)

```bash
cd ~/BeeWare-Project && git pull --no-rebase   # récupérer le code du PC
pgrep -a mavlink-routerd                        # doit être vide avant un test série
pgrep -a MicroXRCEAgent                         # idem
```

### Règle d'environnement Python sur la Pi (IMPORTANT)
- Le venv conda `ros2_env` n'est **plus auto-activé** (ligne commentée dans `~/.bashrc`,
  backup `~/.bashrc.bak`). Ne plus rien mettre dans `/etc/environment`.
- **Vision / caméra** (picamera2 + cv2 système) : terminal normal, `python3 vision/detect.py`
  ou `python3 vision/video_stream.py` → utilise `/usr/bin/python3` directement.
- **MAVLink / PX4** (pymavlink) : activer le venv à la main : `micromamba activate ros2_env`
  puis `python3 flight/link.py`.
- Ne jamais mélanger : si `echo $PYTHONPATH` affiche un chemin `ros2_env`, faire `unset PYTHONPATH`.

## 9. Questions / réponses actées

- ✅ **Caméra** : Pi Global Shutter Camera IMX296 (**monochrome**), objectif C-mount 3,0 mm F/1.6 (voir calcul optique §4).
  - Lecture caméra optimisée : `format: "YUV420"` + `gray = buf[:H]` → image N&B 1 octet/px, **aucun cvtColor**.
- ✅ **Alimentation** : batterie non définie — le drone est sur **alimentation stabilisée de labo** pour tous les tests.
- ✅ **Mode Offboard** : assigné au **canal RC 4** dans QGC.
- ✅ **Réseau** : Pi et PC sur le même réseau (172.20.10.x) → retour vidéo HTTP OK.
- 📝 **Logs** : à terme, les logs de vol (`logs/`) doivent contenir les logs de **tous** les
  codes Python (caméra, détection ArUco, distance, setpoints envoyés...), pas seulement les
  messages MAVLink bruts → le logger de `main.py` écrira une section par module.
- ✅ **Marqueur** : ArUco **4x4, 3 cm**, cible **2 m** (fallback 5 cm) — voir tableau optique §4. Test à ~1 m tant que l'objectif 3 mm est monté.
- ⬜ **Altitude de hover cible** (ex: 1,5 m) : à définir quand on écrira `config.yaml`.
- ⬜ **Objectif C-mount 12 mm** : nécessaire pour tenir 2 m avec 3 cm — à acheter ou pas.
