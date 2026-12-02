"""Vuelo de REGISTRO sobre la plataforma que oscila en altura (no aterriza, no sigue la oscilacion).

Mantiene el dron centrado sobre el pad (mismo PD horizontal) y:
  CENTRAR     hasta estar a < 20 cm del centro.
  HOVER1      t_hover1 s con velocidad vertical 0 (la Pixhawk mantiene SU altura): lo que cambia la
              altura que ve la camara es el movimiento del pad. Solo corrige muy despacio la altura media.
  ESCALONES   escalones de velocidad vertical (+v, 0, -v, 0) x n_ciclos para medir cuanto tarda el dron
              en obedecer. Se salta un escalon si lo sacaria de [alt_min, alt_max].
  HOVER2      t_hover2 s como HOVER1 (para comprobar que la oscilacion sigue igual).
  FIN         se queda en hover hasta que el piloto tome el mando.
Durante todo el vuelo corre el estimador OscZ y se registran su ajuste y su prediccion a 0.5 y 1.0 s.
"""
from dataclasses import dataclass

import numpy as np

from osc_z import OscZ


@dataclass
class CfgReg:
    t_hover1: float = 30.0
    t_hover2: float = 15.0
    v_esc: float = 0.25           # m/s de cada escalon
    t_esc: float = 2.0            # s de escalon
    t_pausa: float = 3.0          # s de reposo entre escalones
    n_ciclos: int = 3
    alt_min: float = 0.80         # altura media minima sobre el pad (m)
    alt_max: float = 1.90
    k_lento: float = 0.08         # thrust por metro, sobre la altura media (filtrada 4 s)
    tau_media: float = 4.0
    spd_dn: float = 1.5
    spd_up: float = 2.5
    r_entrada: float = 0.20


class Registrador:
    LOG_EXTRA = ("v_cmd", "alt_media", "osc_ok", "osc_f", "osc_amp", "osc_r2", "osc_ahora", "pred_0.5", "pred_1.0")

    def __init__(self, cfg, pd):
        self.c, self.pd = cfg, pd
        self.a_ff = (0.0, 0.0)
        self.reset(0.0, None)

    def reset(self, now, alt):
        self.fase, self.t_fase, self.t_prev = "CENTRAR", now, None
        self.alt_ref = alt                       # altura media objetivo = la de entrada
        self.alt_media = alt
        self.radio = self.vrel = float("nan")
        self.r_lim = self.c.r_entrada
        self.osc = OscZ()
        self.v_cmd = 0.0
        self.plan, self.i_plan = [], 0
        self.log_extra = ("",) * len(self.LOG_EXTRA)
        self._e_prev, self._t_e, self._v = None, 0.0, np.zeros(2)

    def pred(self, now, alt, h):
        """Altura relativa esperada dentro de h s: la de ahora mas lo que cambia la parte oscilante."""
        o = self.osc
        return alt + o.osc(now + h) - o.osc(now) if o.ok else float("nan")

    def _th(self, v):
        return 0.5 + v / (2 * (self.c.spd_up if v > 0 else self.c.spd_dn))

    def update(self, now, e, alt, vz, a_dron=None):
        c = self.c
        dt = min(now - self.t_prev, 0.1) if self.t_prev is not None else 0.0
        self.t_prev = now
        if e is None:                            # sin pad: nivelado y altura fija; el script aborta si dura
            self.v_cmd = 0.0
            self.log_extra = (0.0, f"{self.alt_media:.3f}" if self.alt_media else "", "", "", "", "", "", "", "")
            return 0.0, 0.0, 0.5, False, ""
        roll, pitch = self.pd.update(e, t=now)
        self.radio = float(np.hypot(e[0], e[1]))
        if self._e_prev is not None and 0 < now - self._t_e < 0.2:
            self._v += 0.15 * ((np.asarray(e[:2], float) - self._e_prev) / (now - self._t_e) - self._v)
        self._e_prev, self._t_e = np.array(e[:2], float), now
        self.vrel = float(np.hypot(*self._v))
        if self.alt_ref is None:
            self.alt_ref = alt
        self.alt_media = alt if self.alt_media is None else self.alt_media + dt / c.tau_media * (alt - self.alt_media)
        self.osc.add(now, alt)
        v, lento = 0.0, True
        tf = now - self.t_fase
        if self.fase == "CENTRAR":
            if tf > 1.0 and self.radio < c.r_entrada:
                self.fase, self.t_fase = "HOVER1", now
        elif self.fase == "HOVER1":
            if tf >= c.t_hover1:
                self.fase, self.t_fase, self.i_plan = "ESCALONES", now, 0
                self.plan = [(+c.v_esc, c.t_esc), (0.0, c.t_pausa), (-c.v_esc, c.t_esc), (0.0, c.t_pausa)] * c.n_ciclos
                self.t_paso = now
        elif self.fase == "ESCALONES":
            lento = False
            if self.i_plan >= len(self.plan):
                self.fase, self.t_fase = "HOVER2", now
            else:
                vp, dur = self.plan[self.i_plan]
                # no dejar que un escalon saque la altura media del rango
                if (vp > 0 and self.alt_media > c.alt_max - 0.3) or (vp < 0 and self.alt_media < c.alt_min + 0.3):
                    vp = 0.0
                v = vp
                if now - self.t_paso >= dur:
                    self.i_plan += 1
                    self.t_paso = now
        elif self.fase == "HOVER2":
            if tf >= c.t_hover2:
                self.fase, self.t_fase = "FIN", now
        thrust = self._th(v)
        if lento:                                # correccion MUY lenta de la altura media (no sigue la oscilacion)
            obj = min(max(self.alt_ref, c.alt_min + 0.2), c.alt_max - 0.2)
            thrust += max(-0.03, min(0.03, c.k_lento * (obj - self.alt_media)))
        self.v_cmd = v
        o = self.osc
        self.log_extra = (f"{v:.3f}", f"{self.alt_media:.3f}", int(o.ok), f"{o.f:.3f}", f"{o.amp:.4f}", f"{o.r2:.3f}",
                          f"{o.osc(now):.4f}", f"{self.pred(now, alt, 0.5):.4f}", f"{self.pred(now, alt, 1.0):.4f}")
        return roll, pitch, thrust, False, ""
