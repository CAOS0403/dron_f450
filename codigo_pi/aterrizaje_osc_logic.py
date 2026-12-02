"""Aterrizaje sobre la plataforma que OSCILA EN Z (sigue al pad en X-Y y en altura).

Calibracion de la plataforma (vuelo registrar-seco del 2026-11-19, tramo 113-158 s):
  ~0.126 Hz (periodo ~7.9 s), +/-6 cm (15-19 cm pico a pico), R2 0.78, forma algo aplanada.
  Velocidad maxima del pad ~ 2*pi*0.126*0.06 = 0.05 m/s.

Usa las mismas fases y protecciones que aterrizaje_logic.Aterrizador (CENTRAR, BAJAR, SEGUIR, FINAL,
REENGANCHAR, TOQUE, LAND) y agrega:

1. Estimador de la altura del pad en un marco fijo:  z_pad = z_dron - alt_camara.
   z_dron sale del MODELO de la respuesta vertical identificada (retraso 0.3 s + primer orden 0.8 s)
   aplicado a la velocidad que se le mando a la Pixhawk (la altura del barometro brinca y no sirve).
   Mientras el script no manda (prueba en seco o piloto en ALT_HOLD con gas al centro) se supone
   que el dron mantiene su altura. El error lento del modelo lo absorben los terminos c + d*t de OscZ.
   Corre desde antes de entrar a GUIDED: no se reinicia con reset().
2. Feedforward en Z: a la velocidad pedida se le suma la velocidad del pad predicha zff_pred s adelante
   (compensa el retraso del dron). Asi la bajada es RELATIVA al pad: si el pad sube, el dron sube con el.
3. No empieza la bajada final (FINAL) hasta que el estimador este listo (o pasen t_osc_espera s), y no
   baja si la oscilacion medida es mayor que osc_amp_max (la plataforma no es la calibrada).
4. Toque sincronizado: la bajada final (FINAL) solo arranca desde SEGUIR si al momento previsto del
   contacto (~2.8 s despues) el pad NO va subiendo (vel. < toque_vpad_max). Espera como mucho
   t_espera_max s y luego baja igual. Se decide ARRIBA, a alt_seguir: con la respuesta vertical del dron
   (0.3 s + 0.8 s) no alcanza a frenar si espera a alt_final (en simulacion se pasaba ~9 cm y tocaba).
5. El tiempo maximo de TOQUE incluye lo que puede bajar el pad mientras tanto.

Si el estimador no es confiable (R2 bajo, frecuencia pegada al limite, amplitud absurda) todo lo
anterior se apaga solo y queda el aterrizaje relativo de siempre (que ya sigue la altura que ve la camara).
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from aterrizaje_logic import Aterrizador, Cfg
from osc_z import OscZ


@dataclass
class CfgOsc(Cfg):
    # plataforma calibrada 2026-11-19
    osc_f0: float = 0.126
    osc_amp0: float = 0.06
    # estimador (busqueda de frecuencia acotada alrededor de la calibrada)
    osc_fmin: float = 0.08
    osc_fmax: float = 0.30
    osc_df: float = 0.005
    osc_win: float = 10.0          # s (con 16-20 s la prediccion no mejoraba, ver 2026-11-19)
    osc_r2_min: float = 0.35
    osc_amp_min: float = 0.012     # menos que esto: pad practicamente quieto en Z (no hace falta ff)
    osc_amp_max: float = 0.20      # mas que esto: no se cree / no es la plataforma calibrada -> no baja
    t_osc_espera: float = 15.0     # s en SEGUIR esperando al estimador; despues baja sin ff en Z
    # feedforward en Z
    zff: float = 1.0               # 0 = apagado
    zff_pred: float = 0.6          # s de adelanto (retraso 0.3 s + parte de la constante de 0.8 s)
    zff_vmax: float = 0.12         # m/s, limite de la velocidad del pad que se suma
    # modelo de la respuesta vertical del dron (vuelos del 13-nov)
    z_retraso: float = 0.3
    z_tau: float = 0.8
    # toque sincronizado con la oscilacion
    toque_vpad_max: float = 0.02   # m/s: no tocar con el pad subiendo mas rapido que esto
    toque_ventana: float = 0.6     # s, +/- alrededor del contacto previsto
    t_espera_max: float = 3.0      # s maximo esperando el momento; luego baja igual (0 = no espera)


class EstPlataformaZ:
    """Altura del pad en un marco fijo (m, + = pad arriba) a partir del modelo del dron y la camara."""

    def __init__(self, c):
        self.c = c
        self.osc = OscZ(win=c.osc_win, fmin=c.osc_fmin, fmax=c.osc_fmax, df=c.osc_df)
        self.z = 0.0                # altura del dron segun el modelo (m, origen arbitrario)
        self.vz = 0.0
        self.cola = deque()         # (t, v_cmd) para el retraso puro
        self.t = None
        self.v_cmd = self.v_d = 0.0
        self.t_primero = None       # primera medicion del pad
        self.pad_z = float("nan")
        self.amps = deque()         # (t, amplitud) de los ajustes de los ultimos osc_win s

    def avanzar(self, now):
        """Integra el modelo hasta now con los comandos mandados."""
        c = self.c
        if self.t is None or not 0 < now - self.t < 0.5:
            self.t = now
            return
        dt = now - self.t
        self.t = now
        self.cola.append((now, self.v_cmd))
        while self.cola and now - self.cola[0][0] >= c.z_retraso:
            self.v_d = self.cola.popleft()[1]               # comando que la Pixhawk esta obedeciendo ahora
        self.vz += min(1.0, dt / c.z_tau) * (self.v_d - self.vz)
        self.z += self.vz * dt

    def medir(self, now, alt):
        self.pad_z = self.z - alt
        t_fit = self.osc.t_fit
        self.osc.add(now, self.pad_z)
        if self.osc.ok and self.osc.t_fit != t_fit:            # ajuste nuevo: guardar su amplitud
            self.amps.append((now, self.osc.amp))
        while self.amps and now - self.amps[0][0] > self.c.osc_win:
            self.amps.popleft()
        if self.t_primero is None:
            self.t_primero = now

    def ajuste_bueno(self):
        """El ajuste senoidal describe bien al pad (sirve para el feedforward aunque la amplitud sea grande)."""
        o, c = self.osc, self.c
        return (o.ok and o.r2 >= c.osc_r2_min and c.osc_fmin + c.osc_df < o.f < c.osc_fmax - c.osc_df
                and c.osc_amp_min <= o.amp <= 0.5)

    def confiable(self):
        """Ajuste bueno y dentro de lo permitido para aterrizar."""
        return self.ajuste_bueno() and not self.demasiado()

    def quieto(self):
        """El estimador ya vio suficiente y el pad casi no se mueve en Z."""
        return self.osc.ok and self.osc.amp < self.c.osc_amp_min

    def amp_reciente(self):
        """Mediana de la amplitud de los ajustes de los ultimos osc_win s (un ajuste suelto no la mueve)."""
        return float(np.median([a for _, a in self.amps])) if self.amps else 0.0

    def demasiado(self):
        """Oscilacion mayor que la permitida (sin pedir R2: ante la duda, no baja)."""
        return self.amp_reciente() > self.c.osc_amp_max

    def vel_pad(self, t):
        """Velocidad vertical del pad (m/s, + = sube) en el tiempo t; 0 si no es confiable."""
        return self.osc.vel(t) if self.ajuste_bueno() else 0.0


class AterrizadorOsc(Aterrizador):
    LOG_EXTRA = ("z_dron", "pad_z", "osc_ok", "osc_f", "osc_amp", "osc_r2", "vpad_ff", "osc_conf", "espera")

    def __init__(self, cfg, pd):
        self.est = EstPlataformaZ(cfg)
        self.vpad_ff = 0.0
        self.mandando = True        # el script lo pone en False cuando no tiene el mando
        self.t_espera = None
        self.espera = ""
        self.t_seguir0 = None
        super().__init__(cfg, pd)
        self.log_extra = ("",) * len(self.LOG_EXTRA)

    def reset(self, now, alt):
        super().reset(now, alt)     # el estimador de la plataforma NO se reinicia
        self.vpad_ff = 0.0
        self.t_espera = None
        self.espera = ""
        self.t_seguir0 = None

    # ---- Z con feedforward de la velocidad del pad ----
    def _thrust(self, v_ref, alt, vz):
        c = self.c
        v = v_ref + self.vpad_ff                                # velocidad pedida en el marco fijo
        ff = v / (2 * (c.spd_up if v > 0 else c.spd_dn))
        kz, kzd = (c.kz_cerca, c.kzd_cerca) if alt < c.alt_cerca_z else (c.kz, c.kzd)
        dth = ff + kz * (self.alt_ref - alt) - kzd * (vz - v_ref)   # vz y v_ref son relativos al pad
        return 0.5 + max(-c.max_dthrust, min(c.max_dthrust, dth))

    def _listo_para_bajar(self, now):
        c, est = self.c, self.est
        if est.demasiado():
            self.espera = f"oscilacion {est.amp_reciente() * 100:.0f} cm > {c.osc_amp_max * 100:.0f}: NO baja"
            return False
        if est.confiable() or est.quieto():
            return True
        t0 = self.t_seguir0 if self.t_seguir0 is not None else now
        if now - t0 >= c.t_osc_espera:
            self.espera = "estimador Z no confiable: baja sin ff en Z"
            return True
        self.espera = f"estimando oscilacion ({now - t0:.0f}/{c.t_osc_espera:.0f} s)"
        return False

    def t_bajada_final(self):
        """s desde que empieza FINAL (a alt_seguir) hasta que las patas tocan, con las velocidades de Cfg."""
        c = self.c
        t = max(c.alt_seguir - c.alt_frenar, 0.0) / c.v_final
        t += max(c.alt_frenar - c.alt_final, 0.0) / (0.5 * (c.v_final + c.v_toque))
        t += max(c.alt_final - c.alt_suelo, 0.0) / c.v_toque
        return t + c.z_retraso + 0.5 * c.z_tau

    def _momento_ok(self, t_contacto):
        """True si alrededor de t_contacto el pad no va subiendo (o si no hay estimacion confiable)."""
        est, c = self.est, self.c
        if not est.confiable():
            return True
        w = c.toque_ventana
        vmax = max(est.vel_pad(t_contacto + k * w / 2) for k in (-2, -1, 0, 1, 2))
        return vmax <= c.toque_vpad_max

    def _a_toque(self, now, alt):
        super()._a_toque(now, alt)
        if self.est.confiable():                                # el pad puede bajar mientras tanto
            self.t_toque_max += min(1.0, self.est.osc.amp / self.c.v_toque)

    def update(self, now, e, alt, vz, a_dron=None):
        c, est = self.c, self.est
        est.avanzar(now)
        if e is not None:
            est.medir(now, alt)
        self.vpad_ff = 0.0
        if c.zff > 0:
            v = c.zff * est.vel_pad(now + c.zff_pred)
            self.vpad_ff = max(-c.zff_vmax, min(c.zff_vmax, v))
        if self.fase == "SEGUIR":
            self.t_seguir0 = self.t_seguir0 if self.t_seguir0 is not None else now
            self.espera = ""
            if not self._listo_para_bajar(now):
                self.t_ok = None                                # no puede pasar a FINAL todavia
                self.t_espera = None
            elif self._momento_ok(now + c.t_seguro + self.t_bajada_final()):
                self.t_espera = None                            # ventana buena: la espera vuelve a empezar de cero
            elif self.t_ok is not None or self.t_espera is not None:
                # el dron ya esta listo (centrado, quieto, a alt_seguir): solo falta la fase del pad.
                # (vuelo en seco 2026-11-19: sin estos reinicios la espera se agotaba una vez y no volvia a actuar)
                self.t_espera = self.t_espera if self.t_espera is not None else now
                if now - self.t_espera < c.t_espera_max:
                    self.t_ok = None                            # tocaria con el pad subiendo: espera
                    self.espera = f"espera fase del pad ({now - self.t_espera:.1f}/{c.t_espera_max:.0f} s)"
                else:
                    self.espera = "se acabo la espera: baja igual"
        else:
            self.t_espera = None
        roll, pitch, thrust, land, why = super().update(now, e, alt, vz, a_dron)
        if self.fase == "SEGUIR" and self.t_ok is None and self.t_espera is not None:
            self.t_espera = None                                # el dron dejo de estar listo: la espera no cuenta
        # lo que de verdad se le pide a la Pixhawk alimenta el modelo del dron
        est.v_cmd = (thrust - 0.5) * 2 * (c.spd_up if thrust > 0.5 else c.spd_dn) if self.mandando else 0.0
        o = est.osc
        self.log_extra = (f"{est.z:.4f}", f"{est.pad_z:.4f}", int(o.ok), f"{o.f:.3f}", f"{o.amp:.4f}", f"{o.r2:.3f}",
                          f"{self.vpad_ff:.4f}", int(est.confiable()), self.espera)
        return roll, pitch, thrust, land, why

    def texto(self):
        o = self.est.osc
        s = (f"Z pad: {o.f:.3f} Hz +/-{o.amp * 100:.1f} cm R2 {o.r2:.2f} {'OK' if self.est.confiable() else 'no confiable'}"
             f"  ff {self.vpad_ff:+.3f} m/s" if o.ok else "Z pad: juntando datos")
        return s + (f"  | {self.espera}" if self.espera else "")
