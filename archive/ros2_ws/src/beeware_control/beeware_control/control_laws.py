#!/usr/bin/env python3
"""
BeeWare Project - lois de commande pures (aucune dépendance ROS).

Ce module contient tous les calculs mathématiques du pilotage, afin de
pouvoir les tester hors ligne et de garder flight_controller_node.py lisible :

  - conversion des canaux RC (PWM) en entrées normalisées [-1, 1] / [0, 1],
    avec gestion du manche de gaz NON CENTRÉ (style FPV) ;
  - deadband + expo des manches ;
  - filtre médian (anti-bruit pixel, ex. distance ArUco) ;
  - limiteur de slew (consignes sans à-coups) ;
  - asservissement de position horizontal (cascade position -> vitesse -> assiette).

Conventions PX4 (repère NED) :
  - x = avant, y = droite, z = bas ;
  - roll  > 0 : aile droite baissée  -> accélère vers +y ;
  - pitch > 0 : nez levé             -> accélère vers -x ;
  - yaw   > 0 : rotation horaire vue du dessus ;
  - poussée : thrust_body[2] < 0 = vers le haut.
"""

import math
from collections import deque

from beeware_control.pid import PID

# PWM considéré comme "canal absent" (RC_CHANNELS met 0 pour les canaux inutilisés)
PWM_ABSENT = 900


def clamp(v, v_min, v_max):
    return max(v_min, min(v_max, v))


def wrap_angle(a):
    """Ramène un angle dans [-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_euler(q):
    """Quaternion PX4 (w, x, y, z, repère NED) -> (roll, pitch, yaw) en rad."""
    w, x, y, z = q[0], q[1], q[2], q[3]
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    s = clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(s)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


# =====================================================================
# Manches RC
# =====================================================================

def pwm_to_norm(v, invert=False):
    """Canal PWM (1000..2000 µs) -> [-1, 1]. Canal ABSENT -> 0 (neutre)."""
    if v < PWM_ABSENT:          # 0 ou récepteur muet : considérer le stick au neutre
        return 0.0
    n = clamp((float(v) - 1500.0) / 500.0, -1.0, 1.0)
    return -n if invert else n


def throttle_pwm_to_norm(v):
    """Canal de gaz PWM (1000..2000 µs) -> [0, 1]. Absent -> 0 (gaz au minimum).

    Le manche de gaz de la T8FB n'est PAS auto-centré : la valeur brute est
    conservée telle quelle (pas de zone morte), c'est la carte des gaz
    (thrust_idle..thrust_full) qui la traduit en poussée.
    """
    if v < PWM_ABSENT:
        return 0.0
    return clamp((float(v) - 1000.0) / 1000.0, 0.0, 1.0)


def apply_deadband(x, deadband):
    """Zone morte autour de 0, avec re-normalisation [-1, 1]."""
    if abs(x) <= deadband:
        return 0.0
    return clamp((x - math.copysign(deadband, x)) / (1.0 - deadband), -1.0, 1.0)


def apply_expo(x, expo):
    """Courbe expo : adoucit le manche autour du centre (0 = linéaire)."""
    e = clamp(expo, 0.0, 1.0)
    return (1.0 - e) * x + e * x * x * x


class StickMapper:
    """Convertit les canaux RC bruts (ou ManualControlInput) en manches normalisés.

    Mapping par défaut (mode 2) :
      ch1 = roll   (manche droit, horizontal)
      ch2 = pitch  (manche droit, vertical)
      ch3 = gaz    (manche gauche, vertical, NON centré -> [0, 1])
      ch4 = lacet  (manche gauche, horizontal)
    """

    def __init__(self, ch_roll=1, ch_pitch=2, ch_throttle=3, ch_yaw=4,
                 invert_roll=False, invert_pitch=False, invert_throttle=False,
                 invert_yaw=False, deadband=0.08, expo=0.25):
        self.ch_roll = ch_roll
        self.ch_pitch = ch_pitch
        self.ch_throttle = ch_throttle
        self.ch_yaw = ch_yaw
        self.invert_roll = invert_roll
        self.invert_pitch = invert_pitch
        self.invert_throttle = invert_throttle
        self.invert_yaw = invert_yaw
        self.deadband = deadband
        self.expo = expo

    def from_channels(self, channels):
        """channels : liste de PWM (RcChannels.channels). -> (roll, pitch, thr, yaw)."""
        def ch(n):  # canal n (1-based)
            return channels[n - 1] if 0 < n <= len(channels) else 0
        roll = apply_expo(apply_deadband(
            pwm_to_norm(ch(self.ch_roll), self.invert_roll), self.deadband), self.expo)
        pitch = apply_expo(apply_deadband(
            pwm_to_norm(ch(self.ch_pitch), self.invert_pitch), self.deadband), self.expo)
        thr = throttle_pwm_to_norm(ch(self.ch_throttle))
        if self.invert_throttle:
            thr = 1.0 - thr
        yaw = apply_expo(apply_deadband(
            pwm_to_norm(ch(self.ch_yaw), self.invert_yaw), self.deadband), self.expo)
        return roll, pitch, thr, yaw

    def from_normalized(self, roll, pitch, throttle, yaw):
        """Depuis px4_msgs/ManualControlInput (déjà normalisé par PX4)."""
        roll = apply_expo(apply_deadband(
            clamp(roll, -1.0, 1.0) * (-1 if self.invert_roll else 1), self.deadband), self.expo)
        pitch = apply_expo(apply_deadband(
            clamp(pitch, -1.0, 1.0) * (-1 if self.invert_pitch else 1), self.deadband), self.expo)
        yaw = apply_expo(apply_deadband(
            clamp(yaw, -1.0, 1.0) * (-1 if self.invert_yaw else 1), self.deadband), self.expo)
        thr = clamp(throttle, 0.0, 1.0)
        if self.invert_throttle:
            thr = 1.0 - thr
        return roll, pitch, thr, yaw


# =====================================================================
# Utilitaires de filtrage / limitation
# =====================================================================

class MedianFilter:
    """Filtre médian glissant (robuste aux valeurs aberrantes, ex. distance ArUco)."""

    def __init__(self, n=3):
        self.buf = deque(maxlen=max(1, int(n)))

    def update(self, value):
        self.buf.append(float(value))
        s = sorted(self.buf)
        m = len(s) // 2
        return s[m] if len(s) % 2 else 0.5 * (s[m - 1] + s[m])

    def clear(self):
        self.buf.clear()


class SlewLimiter:
    """Limite la vitesse de variation d'une consigne (anti à-coup)."""

    def __init__(self, initial=0.0):
        self.value = initial

    def update(self, target, max_delta_per_s, dt):
        max_delta = max_delta_per_s * dt
        self.value = clamp(target, self.value - max_delta, self.value + max_delta)
        return self.value

    def reset(self, value=0.0):
        self.value = value


# =====================================================================
# Asservissement de position horizontale
# =====================================================================

class CascadeXY:
    """Maintien de position : position -> vitesse -> assiette.

    Entrées : cible (x_t, y_t), position et vitesse mesurées.
    Sorties : consignes d'assiette (roll_sp, pitch_sp) + vitesses consignes.

    Signes (NED) : vers +y -> roll > 0 ; vers +x -> pitch < 0.
    d(erreur)/dt = -vitesse mesurée.
    """

    def __init__(self, pos_kp=1.0, pos_ki=0.0, pos_kd=0.15, pos_out_max=1.2,
                 vel_kp=0.4, vel_out_max=0.35):
        self.pid_vx = PID(pos_kp, pos_ki, pos_kd, -pos_out_max, pos_out_max,
                          i_max=pos_out_max)
        self.pid_vy = PID(pos_kp, pos_ki, pos_kd, -pos_out_max, pos_out_max,
                          i_max=pos_out_max)
        self.vel_kp = vel_kp
        self.vel_out_max = vel_out_max

    def set_gains(self, pos_kp=None, pos_ki=None, pos_kd=None, pos_out_max=None,
                  vel_kp=None, vel_out_max=None):
        if pos_kp is not None or pos_ki is not None or pos_kd is not None:
            self.pid_vx.set_gains(pos_kp, pos_ki, pos_kd)
            self.pid_vy.set_gains(pos_kp, pos_ki, pos_kd)
        if pos_out_max is not None:
            for pid in (self.pid_vx, self.pid_vy):
                pid.out_min, pid.out_max = -pos_out_max, pos_out_max
                pid.i_max = pos_out_max
        if vel_kp is not None:
            self.vel_kp = vel_kp
        if vel_out_max is not None:
            self.vel_out_max = vel_out_max

    def reset(self):
        self.pid_vx.reset()
        self.pid_vy.reset()

    def compute(self, x_t, y_t, x, y, vx, vy, dt):
        vx_sp = self.pid_vx.compute(x_t - x, dt, derivative=-vx)
        vy_sp = self.pid_vy.compute(y_t - y, dt, derivative=-vy)
        roll_sp = clamp(self.vel_kp * (vy_sp - vy),
                        -self.vel_out_max, self.vel_out_max)
        pitch_sp = clamp(-self.vel_kp * (vx_sp - vx),
                         -self.vel_out_max, self.vel_out_max)
        return roll_sp, pitch_sp, vx_sp, vy_sp
