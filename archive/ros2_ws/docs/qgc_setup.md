# Fiche de réglages QGroundControl — BeeWare

À faire APRÈS avoir déployé le nouveau code ROS 2 (packages `beeware_*`),
dans l'ordre. QGC se connecte via le routeur MAVLink de la Pi :

```bash
ssh -L 5760:localhost:5760 martin@barrypi.local
# puis dans QGroundControl : Application Settings > Comm Links > Add
#   Type: TCP, Host: 127.0.0.1, Port: 5760 -> Connect
```

> Noms de paramètres pour PX4 v1.12 (le firmware de la Pixhawk 2.4.8).
> Sur v1.14+ certains noms changent (indiqué quand c'est le cas).

---

## 1. Châssis et firmware

| Réglage | Où | Valeur |
|---|---|---|
| Airframe | Vehicle Setup > Airframe | **Generic Quadrotor x Geometry** (taille 250-450) |
| Firmware | Vehicle Setup > Firmware | PX4 (garder la version qui fait tourner micro-ROS, ≥ v1.12) |
| Reboot | — | après application de l'airframe |

## 2. Calibration des capteurs (Vehicle Setup > Sensors)

1. **Compass** : wizard, drone posé à plat, 6 orientations. Refaire si le drone
   dérive en lacet près de structures métalliques.
2. **Gyroscope** : wizard, drone immobile.
3. **Accéléromètre** : wizard, 6 orientations.
4. **Niveau** : drone à plat.
5. **Télémétrie radio / RC** (Vehicle Setup > Radio) : suivre le wizard,
   bouger tous les sticks et switchs de la T8FB, vérifier que ch1-4 bougent
   et que la barre de gaz va bien de 0 à 100 %.

## 3. Mapping radio (au vol, si besoin)

Si un axe part à l'envers : ne pas recalibrer, inverser dans
`config/control.yaml` (`rc_invert_*`), ou directement dans l'app Bluetooth
Radiolink (moins recommandé : garder la radio standard).

## 4. Modes de vol PX4 sur un switch (Vehicle Setup > Flight Modes)

Objectif : un switch 3 positions (ex. ch5) donne **Position (haut du milieu),
Offboard (haut), Stabilized (bas)**. C'est le moyen propre de passer en
Offboard : le ROS publie déjà ses setpoints à 50 Hz, PX4 accepte le switch
immédiatement.

| Réglage | Valeur |
|---|---|
| Flight Mode Channel | 5 (switch 3 positions de la T8FB) |
| Mode 1 (bas) | **Stabilized** (secours sans GPS, pilotable à la main) |
| Mode 2 (milieu) | **Position** (si GPS/flux optique) sinon Altitude |
| Mode 3 (haut) | **Offboard** (le ROS pilote : manual assisté ou suivi ArUco) |

Dans ROS, le comportement en Offboard est choisi par `/beeware/mode_command`
(`manual` ou `auto`), pas par le switch : le switch ne fait qu'autoriser PX4
à entrer en Offboard.

## 5. Liaison série Pixhawk <-> Pi (déjà en place, à vérifier)

| Paramètre | Valeur | Rôle |
|---|---|---|
| `SER_TEL2_BAUD` | **921600** | bauds TELEM2 (v1.14+ : `MAV_2_BAUD`) |
| `SER_TEL2_CONFIG` | MAVLink (normalement déjà) | v1.14+ : `MAV_2_CONFIG` |

Les streams de données (attitude, GPS, RC, batterie...) sont demandés
automatiquement par le pont ROS au démarrage (`request_streams` dans
`link.yaml`) : rien à régler ici. QGC reçoit tout par le même routeur.

## 6. Failsafes (Vehicle Setup > Safety, ou recherche de paramètres)

### Perte de l'Offboard (le plus important pour nous)

| Paramètre | Valeur recommandée | Pourquoi |
|---|---|---|
| `COM_OF_LOSS_T` | **1.0** (s) | si les setpoints ROS (50 Hz) s'arrêtent > 1 s, PX4 réagit |
| `COM_OBL_RC_ACT` | **0 (Position)** dehors / **3 (Land)** pour les tests indoor | que fait le drone si l'Offboard tombe |
| `COM_RCL_EXCEPT` | **0** (ne pas cocher le bit Offboard) | garder le failsafe RC actif partout : sécurité |

Le nœud ROS publie en continu : si la Pi ou le nœud meurt, le drone
bascule tout seul sur ce failsafe. Le mode `off` de ROS rend aussi la main
proprement à la RC.

### Perte de la RC

| Paramètre | Valeur |
|---|---|
| `COM_RC_LOSS_T` | 0.5 (s) |
| `NAV_RCL_ACT` (dehors) | Return (RTL) si GPS ; sinon Land |

(Côté ROS, la perte RC en mode `manual` passe en maintien sur place ou en
descente douce, mais ça suppose que la Pi fonctionne : le failsafe PX4 est
le filet de sécurité final.)

### Batterie (Vehicle Setup > Power, + paramètres)

| Paramètre | Valeur |
|---|---|
| `BAT_N_CELLS` | nombre d'éléments de votre LiPo (à vérifier !) |
| `BAT_LOW_THR` | 0.15 (alerte à ~15 %) |
| `BAT_CRIT_THR` | 0.07 |
| `COM_LOW_BAT_ACT` | 2 (Land) pour les tests ; 1 (RTL) dehors avec GPS |

## 7. Vol indoor sans GPS

| Paramètre | Valeur | Pourquoi |
|---|---|---|
| `COM_ARM_WO_GPS` | **1** | autoriser l'armement sans fix GPS (tests indoor) |

IMPORTANT : sans GPS ni flux optique, `xy_valid` = false côté PX4, donc :
- le **maintien de position ROS** (manche relâché) et le mode `auto` "hold"
  ne peuvent pas corriger la dérive horizontale ;
- seul le baro donne une altitude (`z_valid`), le PID altitude ROS fonctionne ;
- le drone reste pilotable en `manual` (gaz direct + assiette).

**Recommandation matériel** pour tenue de position indoor complète :
capteur de flux optique + télémètre laser (ARK Flow, Holybro H-Flow, ou
PMW3901 + TFmini). Une fois monté : calibrer `SENS_FLOW_ROT`, régler la
portée (`EKF2_MIN_AGL`), et activer la fusion (v1.12 : `EKF2_AID_MASK` bit 1 ;
v1.14+ : `EKF2_OF_CTRL`). Voir https://docs.px4.io/main/en/sensor/optical_flow.

## 8. Réglage PID de PX4 (AVANT de régler les PID ROS)

Nos PID ROS (assiette -> taux) se posent PAR-DESSUS les boucles internes de
PX4 : les boucles de taux PX4 doivent être bien réglées d'abord.

1. Vehicle Setup > PID Tuning : si **Autotune** est disponible : vol en
   Position mode dehors, sans vent, lancer Autotune, garder les gains.
2. Sinon, régler à la main les `MC_ROLLRATE_*`, `MC_PITCHRATE_*`,
   `MC_YAWRATE_*` et `MC_*_P` (attitude) selon
   https://docs.px4.io/main/en/config_mc/multicopter_pid_tuning_guide.html.
3. Only ensuite : régler les gains ROS (`docs/controle.md`) — banc sans
   hélices, puis vol attaché, puis vol libre.

## 9. Divers recommandé

| Paramètre | Valeur | Pourquoi |
|---|---|---|
| `COM_ARM_EKF_HGT` | par défaut | ne pas toucher si le baro tient |
| `COM_ARM_EKF_POS` / `COM_ARM_EKF_VEL` | par défaut | |
| `CBRK_VELPOS_ERR` | 0 (activé) | le failsafe EKF doit rester actif |
| `SYSID_MYGCS` | 255 | normalement OK pour les commandes du pont ROS |

## 10. Checklist avant premier vol (après tous ces réglages)

- [ ] `colcon build` (ou copie manuelle) + `ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true`
- [ ] Banc SANS hélices : sticks bougent les sorties dans le bon sens
      (`ros2 topic echo /beeware/control/debug`), switch Offboard accepté par PX4
- [ ] `bench_mode:=false` uniquement au dernier moment
- [ ] GPS/flux optique vérifié : `ros2 topic echo /fmu/out/vehicle_local_position` → `xy_valid: true`
- [ ] Batterie pleine, `hover_thrust` réglé (vol attaché d'abord !)
- [ ] Mode `manual` : gaz direct OK, manche droit relâché → tenue de position
- [ ] Mode `auto` avec le marqueur ArUco à 3 m : le drone s'y accroche,
      override pilote (manche droit) testé
- [ ] Kill switch / switch de mode accessible sans regarder la radio

Sources : PX4 Offboard Mode (docs.px4.io/main/en/flight_modes/offboard),
PX4 Optical Flow (docs.px4.io/main/en/sensor/optical_flow),
PX4 Multicopter PID Tuning (docs.px4.io/main/en/config_mc/).
