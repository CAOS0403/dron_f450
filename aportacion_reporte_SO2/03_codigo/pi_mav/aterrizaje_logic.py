"""Logica del aterrizaje sobre un pad que se mueve (sin hardware: se usa en aterrizar.py y en el simulador).

Fases (mientras el script tiene el mando en GUIDED_NOGPS):
  CENTRAR      espera corta al entrar, hasta estar a menos de r_entrada del pad.
  BAJAR        baja rapido (v_bajada) hasta alt_seguir. Frena en proporcion a lo descentrado.
  SEGUIR       se queda a alt_seguir siguiendo al pad con ganancias mas altas. Pasa a FINAL solo
               cuando lleva t_seguro s seguidos con error < r_seguro y velocidad relativa < v_seguro.
  FINAL        baja sin dejar de seguir al pad, frenando de v_final a v_toque entre alt_frenar y
               alt_final. Si el pad se aleja mas de r_fin = 0.30*altura o se pierde arriba de
               alt_ciego, NO aterriza: REENGANCHAR.
  TOQUE        ya comprometido (a <= alt_final, centrado, o el pad salio de la imagen debajo de
               alt_ciego estando centrado): baja a v_toque hasta apoyarse, siguiendo al pad mientras
               lo vea. Pide LAND al llegar a la altura de posado o al agotarse el tiempo calculado.
  REENGANCHAR  sube a alt_seguir para volver a ver el pad y regresa a SEGUIR.
  LAND         lo pone el script cuando TOQUE termina: la Pixhawk detecta el suelo y desarma.
Sin pad: sigue hacia donde lo vio por ultima vez durante coast_s (inclinacion limitada) y sube.
"""
import math
from dataclasses import dataclass

import numpy as np

G = 9.81


@dataclass
class Cfg:
    # X-Y lejos / cerca del pad
    kp: float = 2.0
    kd: float = 1.5
    max_deg: float = 7.0
    alt_cerca: float = 0.48       # debajo de esto usa las ganancias de seguimiento
    kp_cerca: float = 2.5
    kd_cerca: float = 2.0
    max_deg_cerca: float = 10.0
    # Z
    kz: float = 0.10
    kzd: float = 0.05
    # Identificado con los vuelos del 13-nov: la Pixhawk obedece la velocidad vertical pedida con
    # ~0.3 s de retraso + ~0.8 s de constante de tiempo (ganancia ~1). Por eso con kz 0.10 la altura
    # de 0.40 m vario entre 0.22 y 0.82 m y el frenado de ultimo segundo no llegaba a tiempo.
    # Con ese retraso kz no puede subir mucho (0.16 deja ~45 grados de margen al subir).
    alt_cerca_z: float = 0.75
    kz_cerca: float = 0.16
    kzd_cerca: float = 0.15
    max_dthrust: float = 0.15
    spd_dn: float = 1.5           # WP_SPD_DN: m/s con thrust 0.0
    spd_up: float = 2.5           # WP_SPD_UP: m/s con thrust 1.0
    v_bajada: float = 0.35
    v_final: float = 0.18         # lenta desde el inicio: el frenado tarda ~1 s en hacer efecto
    v_subir: float = 0.25
    # alturas (lente sobre el pad)
    alt_seguir: float = 0.40
    alt_final: float = 0.15       # a esta altura, si esta centrado, se compromete: fase TOQUE
    alt_ciego: float = 0.20
    alt_frenar: float = 0.30      # la bajada final empieza a frenar aqui
    v_toque: float = 0.15         # velocidad pedida al llegar al pad (la real sale mayor: la Pixhawk se pasa)
    alt_suelo: float = 0.057      # altura del lente con el dron posado
    r_escape: float = 0.10        # en TOQUE, si aun ve el pad y se aleja mas que esto, sube y reintenta
    # criterios
    hold: float = 0.5
    r_entrada: float = 0.20
    r_seguro: float = 0.06
    v_seguro: float = 0.15
    t_seguro: float = 0.5
    r_land: float = 0.05
    v_land: float = 0.25
    coast_s: float = 0.6
    coast_deg: float = 4.0
    # seguimiento del pad en movimiento: observador de la aceleracion del pad (feedforward)
    ff: float = 1.0               # 0 = sin feedforward (PD puro); 1 = usa toda la aceleracion estimada
    ff_w: float = 8.0             # rad/s, rapidez del observador
    ff_max: float = 0.8           # m/s^2, limite del feedforward
    ff_pred: float = 0.3          # s, adelanto del feedforward (compensa el retraso del dron)
    lost_subir: float = 0.3       # s sin pad antes de empezar a subir
    t_subir_max: float = 2.0      # s maximos subiendo a ciegas


class Aterrizador:
    def __init__(self, cfg, pd):
        self.c, self.pd = cfg, pd
        self.reset(0.0, None)

    def reset(self, now, alt):
        self.fase = "CENTRAR"
        self.t_entry = now
        self.alt_ref = alt
        self.t_prev = None
        self.t_ok = None              # desde cuando se cumple "seguro"
        self.e_last, self.alt_last, self.t_seen = None, alt, None
        self.radio, self.vrel, self.r_lim = float("nan"), float("nan"), float("nan")
        self.n_reenganches = 0
        self.t_toque, self.t_toque_max = None, 0.0
        self._v, self._e_prev, self._t_e = np.zeros(2), None, 0.0
        self.ob_e, self.ob_v, self.ob_a, self.ob_j, self.ob_t = None, np.zeros(2), np.zeros(2), np.zeros(2), None

    def _observador(self, now, e, a_dron):
        """Estima la aceleracion del pad: e'' = a_pad - a_dron, con a_dron = g*tan(actitud medida)."""
        c = self.c
        z = np.asarray(e[:2], float)
        if self.ob_e is None or self.ob_t is None or not 0 < now - self.ob_t < 0.2:
            self.ob_e, self.ob_v, self.ob_a, self.ob_j = z.copy(), np.zeros(2), np.zeros(2), np.zeros(2)
        else:
            dt = now - self.ob_t
            self.ob_e = self.ob_e + self.ob_v * dt
            self.ob_v = self.ob_v + (self.ob_a - np.asarray(a_dron, float)) * dt
            r = z - self.ob_e
            w = c.ff_w
            a_prev = self.ob_a.copy()
            self.ob_e = self.ob_e + min(1.0, 3 * w * dt) * r
            self.ob_v = self.ob_v + 3 * w * w * dt * r
            self.ob_a = self.ob_a + w ** 3 * dt * r
            self.ob_j += 0.1 * ((self.ob_a - a_prev) / dt - self.ob_j)
        self.ob_t = now
        a = self.ob_a + c.ff_pred * self.ob_j
        n = float(np.hypot(*a))
        return a * min(1.0, c.ff_max / n) if n > 1e-6 else a

    def _thrust(self, v_ref, alt, vz):
        c = self.c
        ff = v_ref / (2 * (c.spd_up if v_ref > 0 else c.spd_dn))
        kz, kzd = (c.kz_cerca, c.kzd_cerca) if alt < c.alt_cerca_z else (c.kz, c.kzd)
        dth = ff + kz * (self.alt_ref - alt) - kzd * (vz - v_ref)
        return 0.5 + max(-c.max_dthrust, min(c.max_dthrust, dth))

    def update(self, now, e, alt, vz, a_dron=None):
        """e = [adelante, derecha] del pad (m) o None si no se ve; alt, vz = altura filtrada y velocidad
        vertical (solo validas si e no es None). Devuelve (roll_deg, pitch_deg, thrust, land, motivo)."""
        c = self.c
        dt = min(now - self.t_prev, 0.1) if self.t_prev is not None else 0.0
        self.t_prev = now
        if e is None:
            return self._sin_pad(now)

        cerca = alt < c.alt_cerca
        self.pd.kp, self.pd.kd = (c.kp_cerca, c.kd_cerca) if cerca else (c.kp, c.kd)
        self.pd.max_deg = c.max_deg_cerca if cerca else c.max_deg
        a_ff = (0.0, 0.0)
        if a_dron is not None and c.ff > 0:
            a_est = self._observador(now, e, a_dron)
            if cerca:
                a_ff = c.ff * a_est
        self.a_ff = a_ff
        roll, pitch = self.pd.update(e, a_ff=a_ff, t=now)
        radio = float(np.hypot(e[0], e[1]))
        # velocidad relativa suavizada (~0.12 s) para decidir; la del PD es mas ruidosa
        if self._e_prev is not None and 0 < now - self._t_e < 0.2:
            self._v += 0.15 * ((np.asarray(e[:2], float) - self._e_prev) / (now - self._t_e) - self._v)
        else:
            self._v[:] = 0.0
        self._e_prev, self._t_e = np.array(e[:2], float), now
        vrel = float(np.hypot(*self._v))
        self.radio, self.vrel = radio, vrel
        self.e_last, self.alt_last, self.t_seen = np.array(e[:2], float), alt, now
        if self.alt_ref is None:
            self.alt_ref = alt
        self.alt_ref = min(max(self.alt_ref, alt - 0.15), alt + 0.15)
        v_ref, land, why = 0.0, False, ""

        if self.fase == "CENTRAR":
            self.r_lim = c.r_entrada
            if now - self.t_entry >= c.hold and radio < c.r_entrada:
                self.fase = "BAJAR" if alt > c.alt_seguir + 0.05 else "SEGUIR"
        if self.fase == "BAJAR":
            r_ok = min(0.15, max(0.05, 0.25 * alt))
            self.r_lim = r_ok
            s = min(1.0, max(0.0, (1.6 * r_ok - radio) / (0.6 * r_ok)))      # 1 centrado .. 0 descentrado
            v = min(c.v_bajada, max(0.08, 0.7 * (alt - c.alt_seguir))) * s     # frena ~0.5 m antes
            v_ref = -v
            self.alt_ref = max(self.alt_ref - v * dt, c.alt_seguir)
            if alt <= c.alt_seguir + 0.04:
                self.fase, self.t_ok = "SEGUIR", None
        elif self.fase == "SEGUIR":
            self.alt_ref = c.alt_seguir
            self.r_lim = c.r_seguro
            if radio < c.r_seguro and vrel < c.v_seguro and abs(alt - c.alt_seguir) < 0.12:
                self.t_ok = self.t_ok if self.t_ok is not None else now
                if now - self.t_ok >= c.t_seguro:
                    self.fase = "FINAL"
            else:
                self.t_ok = None
        elif self.fase == "REENGANCHAR":
            self.r_lim = c.r_seguro
            v_ref = c.v_subir
            self.alt_ref = min(self.alt_ref + c.v_subir * dt, c.alt_seguir)
            if alt >= c.alt_seguir - 0.06:
                self.fase, self.t_ok = "SEGUIR", None
        if self.fase == "FINAL":
            r_fin = max(c.r_land, 0.30 * alt)
            self.r_lim = r_fin
            if radio > r_fin:                                   # ya no es seguro: arriba otra vez
                self.fase, self.n_reenganches = "REENGANCHAR", self.n_reenganches + 1
                v_ref = c.v_subir
            elif alt <= c.alt_final:
                self.r_lim = c.r_land
                if radio < c.r_land and vrel < c.v_land:
                    self._a_toque(now, alt)                     # centrado y bajo: se compromete a tocar
                else:
                    self.alt_ref = c.alt_final                  # espera a esta altura hasta centrarse
            else:
                # frena al acercarse: de v_final (arriba de alt_frenar) a v_toque (en alt_final)
                k = min(1.0, max(0.0, (alt - c.alt_final) / max(c.alt_frenar - c.alt_final, 1e-3)))
                v = c.v_toque + (c.v_final - c.v_toque) * k
                v_ref = -v
                self.alt_ref = max(self.alt_ref - v * dt, c.alt_final, alt - 0.05)
        if self.fase == "TOQUE":
            self.r_lim = c.r_escape
            if radio > c.r_escape and alt > c.alt_suelo + 0.04:
                self.fase, self.n_reenganches = "REENGANCHAR", self.n_reenganches + 1
                v_ref = c.v_subir
            else:
                v_ref = -c.v_toque
                self.alt_ref = alt - 0.02                       # baja a velocidad constante hasta apoyarse
                if alt <= c.alt_suelo + 0.02 or now - self.t_toque > self.t_toque_max:
                    land, why = True, f"tocando: lente a {alt:.2f} m, error {radio * 100:.0f} cm"
        return roll, pitch, self._thrust(v_ref, alt, vz), land, why

    def _a_toque(self, now, alt):
        c = self.c
        self.fase, self.t_toque = "TOQUE", now
        self.t_toque_max = max(alt - c.alt_suelo, 0.0) / c.v_toque + 0.5

    def _sin_pad(self, now):
        c = self.c
        lost = now - self.t_seen if self.t_seen is not None else 99.0
        roll = pitch = 0.0
        if self.e_last is not None and lost < c.coast_s:        # seguir hacia donde se vio el pad
            a = c.kp * self.e_last
            lim = math.radians(c.coast_deg)
            pitch = -math.degrees(max(-lim, min(lim, math.atan2(a[0], G))))
            roll = math.degrees(max(-lim, min(lim, math.atan2(a[1], G))))
        if lost > 0.3:
            self.pd.reset()
            self.ob_e = None
        self.t_ok = None
        if (self.fase == "FINAL" and self.alt_last is not None and self.alt_last < c.alt_ciego
                and self.radio < c.r_land + 0.01 and self.vrel < c.v_land and lost > 0.1):
            self._a_toque(now - lost, self.alt_last)            # el pad ya no cabe en la imagen: termina de bajar
        if self.fase == "TOQUE":                                # sin pad: nivelado (o hacia donde lo vio) y bajando lento
            if now - self.t_toque > self.t_toque_max:
                return 0.0, 0.0, 0.5 - c.v_toque / (2 * c.spd_dn), True, f"tocando sin ver el pad (ultimo error {self.radio * 100:.0f} cm)"
            return roll, pitch, 0.5 - c.v_toque / (2 * c.spd_dn), False, ""
        if self.fase in ("BAJAR", "SEGUIR", "FINAL", "REENGANCHAR") and lost > c.lost_subir:
            if self.fase != "REENGANCHAR":
                self.fase, self.n_reenganches = "REENGANCHAR", self.n_reenganches + 1
            if lost < c.lost_subir + c.t_subir_max:
                return roll, pitch, 0.5 + c.v_subir / (2 * c.spd_up), False, ""
        if self.fase == "FINAL" and lost <= c.lost_subir:
            return roll, pitch, 0.5, False, ""                  # deja de bajar en cuanto no ve el pad
        return roll, pitch, 0.5, False, ""
