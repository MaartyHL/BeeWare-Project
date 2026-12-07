"""Classe PID réutilisable pour le contrôle de vol BeeWare.

Caractéristiques :
  - clamp de la sortie (out_min / out_max) ;
  - anti-windup : clamp de l'intégrale (i_max) ;
  - dérivée filtrée (d_alpha, 1.0 = pas de filtrage) ; on peut fournir la
    dérivée de l'erreur directement (paramètre `derivative`), typiquement
    d(erreur)/dt = -d(mesure)/dt quand la consigne est constante, ce qui
    évite le « derivative kick » lors d'un changement de consigne ;
  - `set_gains()` permet de modifier kp/ki/kd à chaud (ros2 param set).
"""


class PID:
    def __init__(self, kp=0.0, ki=0.0, kd=0.0, out_min=-1e9, out_max=1e9,
                 i_max=1e9, d_alpha=0.2):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.i_max = i_max
        self.d_alpha = d_alpha  # 1.0 = pas de filtrage de la dérivée
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_deriv = 0.0
        self.has_prev = False

    def set_gains(self, kp=None, ki=None, kd=None):
        """Mise à jour à chaud des gains (conservateur : None = inchangé)."""
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd

    def reset(self):
        """Réinitialise l'intégrale et la dérivée (à faire à chaque changement de mode)."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_deriv = 0.0
        self.has_prev = False

    def compute(self, error, dt, derivative=None):
        """Retourne la commande pour l'erreur donnée.

        error      : consigne - mesure (dans l'unité de la consigne)
        dt         : pas de temps en secondes
        derivative : d(erreur)/dt si on la connaît déjà (ex : -d(mesure)/dt
                     quand la consigne est fixe) ; sinon calculée sur l'erreur
        """
        if dt <= 0.0:
            dt = 1e-3
        p = self.kp * error
        self.integral = max(-self.i_max, min(self.i_max, self.integral + error * dt))
        if derivative is not None:
            d_raw = derivative
        elif self.has_prev:
            d_raw = (error - self.prev_error) / dt
        else:
            d_raw = 0.0
        d_filt = self.d_alpha * d_raw + (1.0 - self.d_alpha) * self.prev_deriv
        self.prev_deriv = d_filt
        self.prev_error = error
        self.has_prev = True
        out = p + self.ki * self.integral + self.kd * d_filt
        return max(self.out_min, min(self.out_max, out))
