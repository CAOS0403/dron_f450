"""Lazo externo de posicion PD + feedforward -> angulos roll/pitch para SET_ATTITUDE_TARGET.

Entrada: posicion del marcador respecto al dron (camara hacia abajo).
Salida: roll/pitch en grados (positivo roll = ala derecha abajo -> el dron va a la derecha,
positivo pitch = nariz arriba -> el dron va hacia atras).

    ctl = PDFF(kp=1.2, kd=0.8, max_deg=10)
    e = cam_to_level(tvec, fc.attitude.roll, fc.attitude.pitch)   # [adelante, derecha, abajo] m
    roll, pitch = ctl.update(e[:2], a_ff=(0, 0))
"""
import math
import time

import numpy as np

G = 9.81


def cam_to_level(tvec_cam, roll, pitch, cam_yaw_deg=0.0):
    """Marcador en marco de camara -> marco nivelado del dron [adelante, derecha, abajo] (m).

    Supone la camara mirando hacia abajo con la parte de arriba de la imagen hacia la
    nariz del dron (cam_yaw_deg=0). Si la montas girada, pon el angulo (sentido horario
    visto desde arriba). roll/pitch en rad (de ATTITUDE) quitan el efecto de la
    inclinacion del dron: sin esto, inclinarse 5 deg a 1 m de altura parece 9 cm de error.
    """
    x, y, z = tvec_cam
    c, s = math.cos(math.radians(cam_yaw_deg)), math.sin(math.radians(cam_yaw_deg))
    fwd, right = -y, x                              # imagen: arriba = adelante, derecha = derecha
    v_body = np.array([c * fwd - s * right, s * fwd + c * right, z])
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    R_roll = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    R_pitch = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return R_pitch @ R_roll @ v_body


class PDFF:
    def __init__(self, kp=1.2, kd=0.8, max_deg=10.0, d_alpha=0.3, max_dt=0.2):
        """kp [1/s^2], kd [1/s]: a_cmd = kp*e + kd*de/dt + a_ff  (m/s^2).

        d_alpha: filtro paso bajo de la derivada (0..1, mas bajo = mas suave).
        max_dt: si pasa mas tiempo entre muestras (marcador perdido) se reinicia la derivada.
        """
        self.kp, self.kd, self.max_deg = kp, kd, max_deg
        self.d_alpha, self.max_dt = d_alpha, max_dt
        self.reset()

    def reset(self):
        self._e_prev, self._t_prev = None, None
        self.e_dot = np.zeros(2)

    def update(self, e, a_ff=(0.0, 0.0), t=None):
        """e = [adelante, derecha] (m) del marcador respecto al dron. Devuelve (roll_deg, pitch_deg)."""
        t = time.monotonic() if t is None else t
        e = np.asarray(e, float)
        if self._t_prev is not None and 0 < t - self._t_prev < self.max_dt:
            raw = (e - self._e_prev) / (t - self._t_prev)
            self.e_dot += self.d_alpha * (raw - self.e_dot)
        else:
            self.e_dot[:] = 0
        self._e_prev, self._t_prev = e, t

        a_fwd, a_right = self.kp * e + self.kd * self.e_dot + np.asarray(a_ff, float)
        lim = math.radians(self.max_deg)
        pitch = -max(-lim, min(lim, math.atan2(a_fwd, G)))    # ir adelante = nariz abajo
        roll = max(-lim, min(lim, math.atan2(a_right * math.cos(pitch), G)))
        return math.degrees(roll), math.degrees(pitch)
