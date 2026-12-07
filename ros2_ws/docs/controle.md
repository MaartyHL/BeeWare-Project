# Pilotage & réglage PID (`beeware_control/flight_controller_node`)

## Les modes (topic `/beeware/mode_command`, std_msgs/String)

| Mode | Comportement |
|---|---|
| `manual` | Pilotage RC assisté. Manche **gauche vertical = gaz direct** (le manche de la T8FB n'est pas auto-centré : valeur conservée, style FPV). Manche **droit = translation** ; dès qu'il est relâché (zone morte `stick_deadband`), le drone **maintient sa position** (cascade PID position→vitesse→assiette), la cible est **recapturée à chaque relâchement** : le drone reste là où il est, il ne "rentre" pas à son point de départ. Manche **gauche horizontal = lacet** ; relâché → maintien du cap courant. `pilot_style`: "stabilise" (manche→assiette, remise à plat auto) ou "direct" (manche→taux, plus vif). |
| `hold` | **Offboard sur-place** : position (x,y), altitude (z) et cap figés à l'entrée du mode. Le drone garde exactement la même altitude qu'avant le passage en Offboard et tient sa position (cascade PID + PID altitude baro + PID cap). |
| `auto` | `hold` tant que le marqueur n'est pas vu, puis **suivi ArUco** (3 cm) à `target_distance_m` (3 m) : PID de distance → assiette d'avance, erreur horizontale → lacet, erreur verticale → trim de poussée, PID altitude baro sur le z figé à l'entrée. Marqueur perdu > `watchdog_vision_s` → retour en **hold** (cible recapturée UNE FOIS au moment de la perte). **Override pilote** : bouger le manche droit ou le lacet (`override_stick`) → retour en `manual`. |
| `off` | Arrêt de la publication → PX4 quitte l'Offboard, la RC reprend la main. |

Sécurités : `bench_mode` bride la poussée (banc sans hélices) ; perte RC en
`manual` → maintien sur place si position valide, sinon **descente douce**
(`descend_thrust`) ; setpoints neutres tant que `/fmu/out/*` n'arrive pas ;
clamp de l'erreur d'altitude (`alt_err_max`, jamais de montée pleine
puissance) ; filtre médian sur la distance ArUco ; clamps + slew partout.

## Boucle de contrôle (50 Hz, `/fmu/in/vehicle_rates_setpoint`, body-rate)

```
RC / état PX4 / cible ArUco
        |
        v
  consignes haut niveau (assiette visée, taux de lacet, poussée)
        |
        v
  PID assiette (att_kp/ki/kd)  : erreur d'angle -> taux   [dérivée sur la mesure]
  PID cap      (yaw_kp/ki/kd)  : erreur de cap  -> taux de lacet
  PID altitude (alt_kp/ki/kd)  : erreur de hauteur (m) -> delta de poussée
  cascade maintien (pos_* + vel_kp) : erreur position -> vitesse -> assiette
  PID distance (dist_*)        : erreur de distance ArUco (m) -> assiette d'avance
        |
        v
  clamps + slew -> /fmu/in/vehicle_rates_setpoint + /fmu/in/offboard_control_mode
```

PX4 fait la boucle de taux interne (réglée via QGC : voir `qgc_setup.md`).
Nos PID se posent au-dessus : régler PX4 d'abord, ensuite les gains ROS.

## Réglage des gains (procédure recommandée)

1. **Banc d'essai, sans hélices** : `ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true mode:=manual`
   - Observer : `ros2 topic echo /beeware/control/debug`
   - Vérifier le sens des sticks (sinon `rc_invert_*`), puis montez `att_kp`
     jusqu'à oscillation, redescendez de ~30 %, ajoutez un peu de `att_kd`.
2. **Vol attaché** : `bench_mode:=false`, gaz direct : trouver `hover_thrust`
   (pas de 0.02) pour tenir l'altitude à peu près. Puis régler `alt_kp/kd`.
   Avec GPS/flux optique : régler `pos_kp`, `vel_kp` pour un maintien franc
   sans oscillation.
3. **Vol libre** : `manual` (relâcher le manche droit → le drone se fige en l'air),
   puis switch PX4 Offboard + mode ROS `hold` (sur-place, altitude figée — vérifier
   la tenue), puis `auto` avec le marqueur à 3 m : régler `dist_kp/kd` (réponse
   distance), `track_yaw_kp`, `track_alt_kp` (centrage), `slew_tilt_rad_s` (douceur).

À chaud, à tout moment :
```bash
ros2 param set /flight_controller_node att_kp 3.5
ros2 param set /flight_controller_node hover_thrust 0.62
ros2 param set /flight_controller_node target_distance_m 2.5
ros2 param dump /flight_controller_node > /tmp/reglages_du_jour.yaml
```

Tous les gains sont documentés dans `src/beeware_control/config/control.yaml`.
Réglages QGroundControl (failsafes, modes de vol, tuning PX4) : `qgc_setup.md`.
