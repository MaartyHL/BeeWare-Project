#!/usr/bin/env python3
"""
BeeWare Project - Nœud de pilotage du drone (offboard PX4, body-rate).

Ce nœud lit l'état du véhicule (Pixhawk -> micro-ROS /fmu/out/*), les manches
de la radiocommande (pont MAVLink /beeware/rc/channels, ou /fmu/out/
manual_control_input en secours) et la cible ArUco (/beeware/vision/aruco_target),
calcule les consignes et publie à 50 Hz sur /fmu/in/vehicle_rates_setpoint +
/fmu/in/offboard_control_mode (preuve de vie PX4 : >= 2 Hz, flux actif AVANT
le passage en Offboard).

MODES (topic /beeware/mode_command, std_msgs/String) :
  "manual" : pilotage RC assisté.
      * Manche GAUCHE vertical = GAZ DIRECT (le manche n'est pas auto-centré :
        0 -> ralenti, 1 -> plein gaz, il reste où on le laisse, style FPV).
      * Manche DROIT = translation. Relâché -> MAINTIEN DE POSITION par cascade
        PID (position -> vitesse -> assiette) : le drone reste sur place, la
        cible de maintien est RECAPTURÉE à chaque relâchement (il ne "rentre"
        pas à son point de départ).
      * Manche GAUCHE horizontal = LACET ; relâché -> maintien du cap courant.
      * pilot_style : "stabilise" (manche -> assiette, remise à plat auto) ou
        "direct" (manche -> taux de rotation, plus vif).
  "hold"   : OFFBOARD sur place. La cible (x, y, z, cap) est FIGÉE à l'entrée
      du mode : le drone garde EXACTEMENT la même altitude qu'avant le passage
      en offboard et fait du sur place (cascade PID position + PID altitude
      baro + PID cap). C'est le mode par défaut conseillé après le switch
      Offboard, le temps de vérifier que tout tient avant le suivi ArUco.
  "auto"   : HOLD tant que le marqueur ArUco n'est pas vu, puis SUIVI du
      marqueur (3 cm) à target_distance_m (3 m) : PID de distance -> assiette
      d'avance, erreur horizontale -> lacet, erreur verticale -> trim de
      poussée, PID altitude baro en base (altitude figée à l'entrée du mode).
      Marqueur perdu > watchdog_vision_s -> retour en HOLD sur place (cible
      recapturée UNE FOIS au moment de la perte, pas en continu).
      SÉCURITÉ PILOTE : bouger le manche droit ou le lacet -> retour en manual.
  "off"    : arrête la publication -> PX4 quitte l'Offboard, la RC reprend.

SÉCURITÉ :
  - bench_mode bride la poussée (banc sans hélices) ;
  - perte RC en manual -> maintien sur place si position valide, sinon
    descente douce (descend_thrust) ;
  - setpoints neutres tant que l'état véhicule n'est pas reçu ;
  - clamp de l'erreur d'altitude (alt_err_max) : jamais de montée pleine
    puissance, même avec z invalide au moment de la capture ;
  - filtre médian sur la distance ArUco, clamps partout, slew limiters.

RÉGLAGES : tous les gains sont dans config/control.yaml, modifiables À CHAUD :
  ros2 param set /flight_controller_node att_kp 3.5
État interne publié sur /beeware/control/debug (JSON, 10 Hz).
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import SetParametersResult
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)

from px4_msgs.msg import (
    OffboardControlMode,
    VehicleRatesSetpoint,
    VehicleStatus,
    VehicleAttitude,
    VehicleAngularVelocity,
    VehicleLocalPosition,
    ManualControlInput,
)
from std_msgs.msg import String
from beeware_msgs.msg import RcChannels, ArucoTarget

from beeware_control.pid import PID
from beeware_control.control_laws import (
    clamp, wrap_angle, quat_to_euler, StickMapper, SlewLimiter,
    CascadeXY, MedianFilter,
)

VALID_MODES = ('manual', 'hold', 'auto', 'off')

# (nom, défaut) de TOUS les paramètres. Un seul endroit à maintenir.
# Les gains PID sont poussés dans les contrôleurs par _sync_gains().
PARAM_TABLE = (
    # --- général ---
    ('mode', 'manual'),
    ('bench_mode', True),          # true = banc d'essai (poussée bridée)
    ('control_hz', 50.0),
    # --- radiocommande (mapping mode 2) ---
    ('rc_channel_roll', 1),
    ('rc_channel_pitch', 2),
    ('rc_channel_throttle', 3),
    ('rc_channel_yaw', 4),
    ('rc_invert_roll', False),
    ('rc_invert_pitch', False),
    ('rc_invert_throttle', False),
    ('rc_invert_yaw', False),
    ('stick_deadband', 0.08),
    ('stick_expo', 0.25),
    ('rc_timeout_s', 1.0),
    # --- pilotage manuel ---
    ('pilot_style', 'stabilise'),  # stabilise (assiette) | direct (taux)
    ('max_tilt_rad', 0.30),        # inclinaison max commandée (~17 deg)
    ('max_rate_rp', 0.8),          # taux max roll/pitch (rad/s)
    ('max_yaw_rate', 1.5),         # taux max de lacet (rad/s)
    ('hold_xy_when_released', True),  # manche droit relâché -> maintien position
    ('yaw_hold_when_centered', True),  # lacet relâché -> maintien du cap
    # --- sécurité pilote en mode auto ---
    ('stick_override', True),      # manche droit/lacet en auto -> retour manual
    ('override_stick', 0.30),      # seuil de déclenchement (0..1)
    # --- poussée (manche de gaz NON centré -> carte directe) ---
    ('thrust_idle', 0.10),         # poussée stick gaz à 0 (léger ralenti)
    ('thrust_full', 0.85),         # poussée à fond de stick
    ('hover_thrust', 0.30),        # poussée de base du stationnaire (à régler !
                                   # XING2 2755KV + 4" 4S : ~0.20-0.35 selon poids)
    ('descend_thrust', 0.30),      # descente douce si perte RC sans position
    ('bench_thrust_min', 0.05),    # bride en mode banc
    ('bench_thrust_max', 0.35),
    # --- PID assiette (erreur rad -> taux rad/s) ---
    ('att_kp', 3.0),
    ('att_ki', 0.1),
    ('att_kd', 0.15),
    # --- PID cap (erreur rad -> taux de lacet rad/s) ---
    ('yaw_kp', 2.0),
    ('yaw_ki', 0.1),
    ('yaw_kd', 0.05),
    # --- PID altitude (erreur m -> delta poussée) ---
    ('alt_kp', 0.40),
    ('alt_ki', 0.08),
    ('alt_kd', 0.25),
    ('alt_out_max', 0.25),
    ('alt_err_max', 1.0),         # clamp erreur d'altitude (m) : anti montée folle
    # --- maintien de position (erreur m -> vitesse m/s -> assiette) ---
    ('pos_kp', 1.0),
    ('pos_ki', 0.0),
    ('pos_kd', 0.15),
    ('pos_out_max', 1.2),
    ('vel_kp', 0.4),
    # --- suivi ArUco (marqueur 3 cm, consigne 3 m) ---
    ('target_distance_m', 3.0),
    ('dist_kp', 0.20),             # erreur de distance (m) -> assiette (rad)
    ('dist_ki', 0.01),
    ('dist_kd', 0.10),
    ('dist_out_max', 0.18),
    ('track_yaw_kp', 1.2),         # err_x normalisée -> taux de lacet (rad/s)
    ('track_yaw_out_max', 0.6),
    ('track_alt_kp', 0.25),        # err_y normalisée -> trim de poussée
    ('track_alt_out_max', 0.10),
    ('deadband_norm', 0.04),       # zone morte des erreurs ArUco normalisées
    ('aruco_median_n', 3),         # filtre médian sur la distance (images)
    ('watchdog_vision_s', 0.4),    # perte marqueur -> maintien sur place
    # --- lissage des sorties ---
    ('slew_tilt_rad_s', 1.5),      # variation max des consignes d'assiette
    ('slew_rate_rad_s', 4.0),      # variation max des taux de consigne
    ('out_alpha', 0.6),            # poids du nouvel échantillon (1 = pas de lissage)
)


class FlightControllerNode(Node):
    def __init__(self):
        super().__init__('flight_controller_node')

        # ---------- Paramètres (une seule table, déclarés en bloc) ----------
        for name, default in PARAM_TABLE:
            self.declare_parameter(name, default)
            setattr(self, name, default)
        for name, _default in PARAM_TABLE:
            setattr(self, name, self.get_parameter(name).value)
        self.mode = str(self.mode).strip().lower()
        self.add_on_set_parameters_callback(self.on_set_parameters)

        # ---------- QoS micro-ROS (BEST_EFFORT, validé en banc) ----------
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

        # ---------- Publishers PX4 (setpoints offboard) ----------
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.rates_pub = self.create_publisher(
            VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', qos)

        # ---------- Subscribers : état véhicule ----------
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status',
                                 self.on_status, qos)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 self.on_attitude, qos)
        self.create_subscription(VehicleAngularVelocity,
                                 '/fmu/out/vehicle_angular_velocity',
                                 self.on_angular_velocity, qos)
        self.create_subscription(VehicleLocalPosition,
                                 '/fmu/out/vehicle_local_position',
                                 self.on_local_position, qos)
        # ---------- Subscribers : RC (2 sources, la plus fraîche gagne) ----------
        self.create_subscription(RcChannels, '/beeware/rc/channels',
                                 self.on_rc_channels, 10)
        self.create_subscription(ManualControlInput,
                                 '/fmu/out/manual_control_input',
                                 self.on_manual_control_input, qos)
        # ---------- Subscribers : vision + commandes de mode ----------
        self.create_subscription(ArucoTarget, '/beeware/vision/aruco_target',
                                 self.on_aruco, 10)
        self.create_subscription(String, '/beeware/mode_command',
                                 self.on_mode_cmd, 10)

        # ---------- Publishers de supervision ----------
        mode_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              history=HistoryPolicy.KEEP_LAST, depth=1)
        self.mode_pub = self.create_publisher(String, '/beeware/mode', mode_qos)
        self.debug_pub = self.create_publisher(String, '/beeware/control/debug', 10)

        # ---------- Contrôleurs (gains = paramètres courants) ----------
        self.sticks = StickMapper(
            self.rc_channel_roll, self.rc_channel_pitch,
            self.rc_channel_throttle, self.rc_channel_yaw,
            self.rc_invert_roll, self.rc_invert_pitch,
            self.rc_invert_throttle, self.rc_invert_yaw,
            self.stick_deadband, self.stick_expo)
        self.cascade_xy = CascadeXY(self.pos_kp, self.pos_ki, self.pos_kd,
                                    self.pos_out_max, self.vel_kp)
        self.pid_roll = PID(self.att_kp, self.att_ki, self.att_kd,
                            -self.max_rate_rp, self.max_rate_rp,
                            i_max=self.max_rate_rp)
        self.pid_pitch = PID(self.att_kp, self.att_ki, self.att_kd,
                             -self.max_rate_rp, self.max_rate_rp,
                             i_max=self.max_rate_rp)
        self.pid_yaw = PID(self.yaw_kp, self.yaw_ki, self.yaw_kd,
                           -self.max_yaw_rate, self.max_yaw_rate,
                           i_max=self.max_yaw_rate)
        self.pid_alt = PID(self.alt_kp, self.alt_ki, self.alt_kd,
                           -self.alt_out_max, self.alt_out_max,
                           i_max=self.alt_out_max)
        self.pid_dist = PID(self.dist_kp, self.dist_ki, self.dist_kd,
                            -self.dist_out_max, self.dist_out_max,
                            i_max=self.dist_out_max)
        self.slew_roll = SlewLimiter(0.0)
        self.slew_pitch = SlewLimiter(0.0)
        self.dist_filter = MedianFilter(self.aruco_median_n)

        # ---------- État véhicule ----------
        self.arming_state = 0
        self.nav_state = -1
        self.roll = self.pitch = self.yaw = 0.0
        self.roll_rate = self.pitch_rate = self.yaw_rate_meas = 0.0
        self.x = self.y = self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.xy_valid = self.z_valid = self.v_valid = False
        self.have_state = False

        # ---------- RC / vision ----------
        self.rc_from_bridge = None     # (t, roll, pitch, thr, yaw)
        self.rc_from_px4 = None
        self.aruco = None
        self.aruco_time = 0.0
        self.aruco_dist_m = 0.0        # distance filtrée (médiane)

        # ---------- Cibles de maintien ----------
        self.x_t = self.y_t = self.z_t = self.yaw_t = 0.0
        self.translation_active = False   # manche droit touché (manual)
        self.yaw_active = False           # lacet touché (manual)
        self.tracking_marker = False      # marqueur suivi (auto)

        # ---------- Sorties lissées ----------
        self.out_roll = self.out_pitch = self.out_yaw = 0.0
        self.out_thrust_up = self.thrust_idle

        self.last_time = time.time()
        self._cycle = 0

        self.timer = self.create_timer(1.0 / float(self.control_hz),
                                       self.timer_callback)
        where = 'BANC (sans hélices)' if self.bench_mode else 'VOL RÉEL'
        self.get_logger().info(
            f"flight_controller_node prêt : mode={self.mode}, "
            f"style={self.pilot_style}, {where}, hz={self.control_hz}")
        self.publish_mode()

    # ==================================================================
    # Paramètres à chaud
    # ==================================================================

    def on_set_parameters(self, params):
        """Chaque `ros2 param set` : met à jour l'attribut + les gains PID."""
        for param in params:
            if hasattr(self, param.name):
                setattr(self, param.name, param.value)
        self._sync_gains([p.name for p in params])
        return SetParametersResult(successful=True)

    def _sync_gains(self, names):
        """Pousse les paramètres de gains dans les contrôleurs (effet immédiat)."""
        if any(n.startswith('att_') for n in names):
            for pid in (self.pid_roll, self.pid_pitch):
                pid.set_gains(self.att_kp, self.att_ki, self.att_kd)
        if any(n.startswith('yaw_') for n in names):
            self.pid_yaw.set_gains(self.yaw_kp, self.yaw_ki, self.yaw_kd)
        if any(n.startswith('alt_') for n in names):
            self.pid_alt.set_gains(self.alt_kp, self.alt_ki, self.alt_kd)
            self.pid_alt.out_min, self.pid_alt.out_max = \
                -self.alt_out_max, self.alt_out_max
            self.pid_alt.i_max = self.alt_out_max
        if any(n.startswith('dist_') for n in names):
            self.pid_dist.set_gains(self.dist_kp, self.dist_ki, self.dist_kd)
            self.pid_dist.out_min, self.pid_dist.out_max = \
                -self.dist_out_max, self.dist_out_max
            self.pid_dist.i_max = self.dist_out_max
        if any(n.startswith('pos_') or n == 'vel_kp' for n in names):
            self.cascade_xy.set_gains(pos_kp=self.pos_kp, pos_ki=self.pos_ki,
                                      pos_kd=self.pos_kd,
                                      pos_out_max=self.pos_out_max,
                                      vel_kp=self.vel_kp)
        if 'max_rate_rp' in names:
            for pid in (self.pid_roll, self.pid_pitch):
                pid.out_min, pid.out_max = -self.max_rate_rp, self.max_rate_rp
        if 'max_yaw_rate' in names:
            self.pid_yaw.out_min, self.pid_yaw.out_max = \
                -self.max_yaw_rate, self.max_yaw_rate
        if 'rc_channel_roll' in names or 'rc_invert_roll' in names or \
           'stick_deadband' in names or 'stick_expo' in names:
            self.sticks = StickMapper(
                self.rc_channel_roll, self.rc_channel_pitch,
                self.rc_channel_throttle, self.rc_channel_yaw,
                self.rc_invert_roll, self.rc_invert_pitch,
                self.rc_invert_throttle, self.rc_invert_yaw,
                self.stick_deadband, self.stick_expo)
        if 'aruco_median_n' in names:
            self.dist_filter = MedianFilter(self.aruco_median_n)

    # ==================================================================
    # Callbacks d'entrée
    # ==================================================================

    def on_status(self, msg):
        self.arming_state = msg.arming_state
        self.nav_state = msg.nav_state
        self.have_state = True

    def on_attitude(self, msg):
        self.roll, self.pitch, self.yaw = quat_to_euler(msg.q)
        self.have_state = True

    def on_angular_velocity(self, msg):
        self.roll_rate = msg.xyz[0]
        self.pitch_rate = msg.xyz[1]
        self.yaw_rate_meas = msg.xyz[2]

    def on_local_position(self, msg):
        self.x, self.y, self.z = msg.x, msg.y, msg.z
        self.vx, self.vy, self.vz = msg.vx, msg.vy, msg.vz
        self.xy_valid = bool(msg.xy_valid)
        self.z_valid = bool(msg.z_valid)
        self.v_valid = bool(msg.v_xy_valid) and bool(msg.v_z_valid)
        self.have_state = True

    def on_rc_channels(self, msg):
        roll, pitch, thr, yaw = self.sticks.from_channels(list(msg.channels))
        self.rc_from_bridge = (time.time(), roll, pitch, thr, yaw)

    def on_manual_control_input(self, msg):
        roll, pitch, thr, yaw = self.sticks.from_normalized(
            msg.roll, msg.pitch, msg.throttle, msg.yaw)
        self.rc_from_px4 = (time.time(), roll, pitch, thr, yaw)

    def on_aruco(self, msg):
        self.aruco = msg
        self.aruco_time = time.time()
        if msg.visible:
            self.aruco_dist_m = self.dist_filter.update(msg.distance_m)
        else:
            self.dist_filter.clear()

    def on_mode_cmd(self, msg):
        m = str(msg.data).strip().lower()
        if m not in VALID_MODES:
            self.get_logger().warn(f"Mode inconnu ignoré : '{msg.data}' "
                                   "(attendu: manual|hold|auto|off)")
            return
        if m == self.mode:
            return
        self.set_mode(m)

    def set_mode(self, m):
        self.mode = m
        self.reset_controllers()
        if m in ('manual', 'hold', 'auto'):
            # Cible de maintien FIGÉE à l'entrée du mode : en hold/auto, le
            # drone garde exactement la position/altitude/cap du moment du
            # switch (il ne "suit" PAS sa position courante ensuite).
            self.capture_hold_target()
        self.publish_mode()
        self.get_logger().info(f"Mode demandé -> {m.upper()} "
                               f"(hold target: x={self.x_t:.2f} y={self.y_t:.2f} "
                               f"z={self.z_t:.2f} yaw={self.yaw_t:.2f})")

    def publish_mode(self):
        msg = String()
        msg.data = self.mode
        self.mode_pub.publish(msg)

    # ==================================================================
    # Gestion des cibles / reset
    # ==================================================================

    def capture_hold_target(self):
        """Mémorise la position/cap COURANTS comme cible de maintien."""
        self.x_t, self.y_t = self.x, self.y
        self.z_t = self.z
        self.yaw_t = self.yaw

    def reset_controllers(self):
        for pid in (self.pid_roll, self.pid_pitch, self.pid_yaw,
                    self.pid_alt, self.pid_dist):
            pid.reset()
        self.cascade_xy.reset()
        self.slew_roll.reset(0.0)
        self.slew_pitch.reset(0.0)
        self.dist_filter.clear()
        self.translation_active = False
        self.yaw_active = False
        self.tracking_marker = False

    def get_sticks(self):
        """Manches (roll, pitch, thr, yaw) ou None si RC perdue.

        Deux sources possibles (pont MAVLink ou PX4) : on prend la plus fraîche.
        """
        now = time.time()
        candidates = [rc for rc in (self.rc_from_bridge, self.rc_from_px4)
                     if rc is not None and (now - rc[0]) < self.rc_timeout_s]
        if not candidates:
            return None
        best = max(candidates, key=lambda rc: rc[0])
        return best[1], best[2], best[3], best[4]

    def thrust_limits(self):
        """Plage de poussée vers le haut [min, max] selon banc/vol."""
        if self.bench_mode:
            return self.bench_thrust_min, self.bench_thrust_max
        return 0.0, self.thrust_full

    def hold_roll_pitch(self, dt):
        """Maintien de position : cascade PID -> (roll_sp, pitch_sp)."""
        if not self.xy_valid:
            return 0.0, 0.0
        roll_sp, pitch_sp, _, _ = self.cascade_xy.compute(
            self.x_t, self.y_t, self.x, self.y,
            self.vx if self.v_valid else 0.0,
            self.vy if self.v_valid else 0.0, dt)
        return roll_sp, pitch_sp

    def hold_altitude_thrust(self, dt):
        """Maintien d'altitude (baro) : PID -> delta de poussée."""
        if not self.z_valid:
            return 0.0
        h, h_t = -self.z, -self.z_t          # altitude positive vers le haut
        err = clamp(h_t - h, -self.alt_err_max, self.alt_err_max)
        # d(erreur)/dt = -dh/dt = +vz (repère NED, z vers le bas)
        return self.pid_alt.compute(err, dt,
                                     derivative=self.vz if self.v_valid else None)

    def hold_yaw_rate(self, dt):
        """Maintien de cap -> taux de lacet."""
        return self.pid_yaw.compute(wrap_angle(self.yaw_t - self.yaw), dt,
                                    derivative=-self.yaw_rate_meas)

    # ==================================================================
    # Boucle de contrôle
    # ==================================================================

    def timer_callback(self):
        now = time.time()
        dt = clamp(now - self.last_time, 1e-3, 0.1)
        self.last_time = now
        self._cycle += 1

        # Sans état véhicule : rien de fiable à publier (setpoints neutres
        # vus par PX4 = preuve de vie, mais on n'arme pas la mécanique).
        if not self.have_state:
            if self._cycle % 100 == 1:
                self.get_logger().warn("Aucun état véhicule (/fmu/out/*) : attente")
            return
        if self.mode == 'off':
            return  # on ne publie plus -> PX4 quitte l'Offboard, la RC reprend

        sticks = self.get_sticks()
        rc_ok = sticks is not None

        # ---- Sécurité pilote : en mode auto, bouger les manches -> manual ----
        if self.mode == 'auto' and self.stick_override and rc_ok:
            roll_n, pitch_n, _thr, yaw_n = sticks
            if max(abs(roll_n), abs(pitch_n), abs(yaw_n)) > self.override_stick:
                self.get_logger().warn("Override pilote (manche) -> MANUAL")
                self.set_mode('manual')
                # on continue ce cycle en manual avec les sticks courants

        # ---- Sécurité RC : perte radio en manual ----
        effective_mode = self.mode
        rc_lost = False
        if self.mode == 'manual' and not rc_ok:
            rc_lost = True
            # si la position est fiable -> maintien complet (hold) ; sinon descente douce
            if self.xy_valid or self.z_valid:
                effective_mode = 'hold'
                self.capture_hold_target()  # fige la cible là où on est
            else:
                effective_mode = 'lost'
            if self._cycle % 25 == 0:
                self.get_logger().warn("RC perdue : maintien sur place (hold)")

        # ---- Vision : marqueur frais ? ----
        marker_fresh = (self.aruco is not None and self.aruco.visible
                        and (now - self.aruco_time) < self.watchdog_vision_s)

        roll_sp, pitch_sp = 0.0, 0.0
        yaw_rate_cmd = 0.0
        thrust_up = self.hover_thrust
        direct_rates = None     # (roll_rate, pitch_rate) si pilot_style direct
        debug_extra = {}

        # ================================================================
        if effective_mode == 'manual':
            roll_n, pitch_n, thr, yaw_n = sticks
            # --- Gaz direct : le manche n'est pas centré, il reste où il est ---
            thrust_up = self.thrust_idle + (self.thrust_full - self.thrust_idle) * thr
            # --- Translation (manche droit) ---
            was_active = self.translation_active
            self.translation_active = max(abs(roll_n), abs(pitch_n)) > 0.0
            if self.translation_active:
                if self.pilot_style == 'direct':
                    direct_rates = (roll_n * self.max_rate_rp,
                                    pitch_n * self.max_rate_rp)
                else:  # 'stabilise'
                    roll_sp = roll_n * self.max_tilt_rad
                    pitch_sp = pitch_n * self.max_tilt_rad
            elif was_active:
                # relâchement du manche : RECAPTURE de la cible là où le drone
                # est maintenant (il ne retourne pas à son point de départ)
                self.capture_hold_target()
            if not self.translation_active and self.hold_xy_when_released:
                roll_sp, pitch_sp = self.hold_roll_pitch(dt)
            # --- Lacet (manche gauche horizontal) ---
            self.yaw_active = abs(yaw_n) > 0.0
            if self.yaw_active:
                yaw_rate_cmd = yaw_n * self.max_yaw_rate
                self.yaw_t = self.yaw     # le maintien de cap suivra le nouveau cap
            elif self.yaw_hold_when_centered:
                yaw_rate_cmd = self.hold_yaw_rate(dt)

        elif effective_mode == 'auto':
            # ---- Mode AUTO : suivi du marqueur ArUco à target_distance_m ----
            if marker_fresh and self.aruco.id >= 0:
                if not self.tracking_marker:
                    self.tracking_marker = True
                    self.get_logger().info("Marqueur ArUco acquis -> suivi")
                # Distance (filtrée) -> assiette d'avance
                err_d = self.target_distance_m - self.aruco_dist_m
                pitch_sp = self.pid_dist.compute(err_d, dt)  # <0 = avancer
                # Erreur horizontale -> lacet (recentrage dans l'image)
                err_x = self.aruco.err_x_norm
                if abs(err_x) < self.deadband_norm:
                    err_x = 0.0
                yaw_rate_cmd = clamp(self.track_yaw_kp * err_x,
                                     -self.track_yaw_out_max, self.track_yaw_out_max)
                # Altitude : PID baro + trim vertical depuis l'image
                thrust_up = self.hover_thrust + self.hold_altitude_thrust(dt)
                err_y = self.aruco.err_y_norm
                if abs(err_y) < self.deadband_norm:
                    err_y = 0.0
                # marqueur en bas de l'image (err_y > 0) -> drone trop haut -> descendre
                thrust_up -= clamp(self.track_alt_kp * err_y,
                                   -self.track_alt_out_max, self.track_alt_out_max)
                debug_extra['aruco'] = {
                    'id': self.aruco.id,
                    'dist_m': round(self.aruco_dist_m, 3),
                    'raw_m': round(self.aruco.distance_m, 3),
                    'err_x': round(err_x, 3), 'err_y': round(err_y, 3),
                    'side_px': round(self.aruco.side_px, 1)}
            else:
                # Marqueur perdu : maintien sur place. La cible de maintien est
                # recapturée UNE SEULE FOIS ici (au moment de la perte), puis
                # figée : le drone tient cette position, il ne dérive pas.
                if self.tracking_marker:
                    self.tracking_marker = False
                    self.capture_hold_target()
                    self.get_logger().warn("Marqueur perdu -> HOLD sur place "
                                           f"(x={self.x_t:.2f} y={self.y_t:.2f} "
                                           f"z={self.z_t:.2f})")
                roll_sp, pitch_sp = self.hold_roll_pitch(dt)
                thrust_up = self.hover_thrust + self.hold_altitude_thrust(dt)
                yaw_rate_cmd = self.hold_yaw_rate(dt)

        elif effective_mode == 'hold':
            # ---- Mode HOLD : sur-place strict, altitude figée à l'entrée ----
            roll_sp, pitch_sp = self.hold_roll_pitch(dt)
            thrust_up = self.hover_thrust + self.hold_altitude_thrust(dt)
            yaw_rate_cmd = self.hold_yaw_rate(dt)

        elif effective_mode == 'lost':
            # RC perdue sans position fiable : assiette nulle + descente douce
            thrust_up = self.descend_thrust
            yaw_rate_cmd = 0.0

        # ================================================================
        # Boucle interne d'assiette : erreur d'angle -> taux
        # ================================================================
        if direct_rates is not None:
            roll_rate_cmd, pitch_rate_cmd = direct_rates
        else:
            roll_sp = self.slew_roll.update(roll_sp, self.slew_tilt_rad_s, dt)
            pitch_sp = self.slew_pitch.update(pitch_sp, self.slew_tilt_rad_s, dt)
            roll_rate_cmd = self.pid_roll.compute(roll_sp - self.roll, dt,
                                                  derivative=-self.roll_rate)
            pitch_rate_cmd = self.pid_pitch.compute(pitch_sp - self.pitch, dt,
                                                    derivative=-self.pitch_rate)

        # ---- Clamps + lissage final ----
        roll_rate_cmd = clamp(roll_rate_cmd, -self.max_rate_rp, self.max_rate_rp)
        pitch_rate_cmd = clamp(pitch_rate_cmd, -self.max_rate_rp, self.max_rate_rp)
        yaw_rate_cmd = clamp(yaw_rate_cmd, -self.max_yaw_rate, self.max_yaw_rate)
        t_min, t_max = self.thrust_limits()
        thrust_up = clamp(thrust_up, t_min, t_max)

        a = clamp(self.out_alpha, 0.05, 1.0)
        self.out_roll += a * (roll_rate_cmd - self.out_roll)
        self.out_pitch += a * (pitch_rate_cmd - self.out_pitch)
        self.out_yaw += a * (yaw_rate_cmd - self.out_yaw)
        self.out_thrust_up += a * (thrust_up - self.out_thrust_up)

        self.publish_setpoints()
        self.publish_debug(sticks, rc_lost, effective_mode, marker_fresh,
                           roll_sp, pitch_sp, debug_extra)

    # ==================================================================
    # Publication
    # ==================================================================

    def publish_setpoints(self):
        ts = int(self.get_clock().now().nanoseconds / 1000)

        mode_msg = OffboardControlMode()
        mode_msg.timestamp = ts
        mode_msg.position = False
        mode_msg.velocity = False
        mode_msg.acceleration = False
        mode_msg.attitude = False
        mode_msg.body_rate = True
        self.offboard_pub.publish(mode_msg)

        rates_msg = VehicleRatesSetpoint()
        rates_msg.timestamp = ts
        rates_msg.roll = self.out_roll
        rates_msg.pitch = self.out_pitch
        rates_msg.yaw = self.out_yaw
        # NED : z négatif = vers le haut
        rates_msg.thrust_body = [0.0, 0.0, -self.out_thrust_up]
        self.rates_pub.publish(rates_msg)

    def publish_debug(self, sticks, rc_lost, effective_mode, marker_fresh,
                      roll_sp, pitch_sp, extra):
        if self._cycle % 5 != 0:   # ~10 Hz
            return
        offboard = self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        armed = self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        debug = {
            'mode': self.mode,
            'effective': effective_mode,
            'armed': armed, 'offboard': offboard, 'rc_lost': rc_lost,
            'rpy': [round(self.roll, 3), round(self.pitch, 3), round(self.yaw, 3)],
            'tilt_sp': [round(roll_sp, 3), round(pitch_sp, 3)],
            'pos': [round(self.x, 2), round(self.y, 2), round(self.z, 2)],
            'valid': {'xy': self.xy_valid, 'z': self.z_valid, 'v': self.v_valid},
            'sticks': None if sticks is None else [round(s, 2) for s in sticks],
            'rates_cmd': [round(self.out_roll, 3), round(self.out_pitch, 3),
                          round(self.out_yaw, 3)],
            'thrust_up': round(self.out_thrust_up, 3),
            'tracking': marker_fresh,
            **extra,
        }
        msg = String()
        msg.data = json.dumps(debug)
        self.debug_pub.publish(msg)
        if self._cycle % 50 == 0:
            self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = FlightControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
