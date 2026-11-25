#!/usr/bin/env python3
"""
Aterrizaje en TIEMPO REAL (23 nov 2026): capa sobre aterrizaje_pd_ff.py, que NO se modifica
(su sha256 esta en pi/VERSION.txt).

Motivo (observacion del profesor): en un caso real (una lancha) el oleaje no es periodico; no se
puede esperar a medir un periodo y una fase. En los vuelos del 23 nov la sincronia por fase no
sirvio: el dron espero 16.6 s quieto y bajo por el respaldo "sin sincronia en 15 s".

Modo nuevo, --sync-modo tiempo_real (o --tiempo-real):
  1. Sin modelo de frecuencia. El Kalman de Z de la plataforma nunca pasa a armonico: 'ca'
     (posicion, velocidad, aceleracion; --rt-q-z) o 'singer' (aceleracion con correlacion
     exponencial, --rt-tau-singer, --rt-sigma-a; por defecto). EstimadorFase sigue midiendo,
     pero solo para el log.
  2. Seguimiento de la altura relativa h_rel = altura del dron - altura del pad. La referencia
     baja a --v-descend (v_bajada) desde que el dron esta centrado, sin altura de espera. El
     comando vertical es el de aterrizaje_pd_ff.py: velocidad del pad (feedforward k_ff_vel) +
     v_bajada + P(D) sobre h_rel_ref - h_rel.
  3. Ventana de contacto evaluada EN CADA CICLO a h_commit. El compromiso empieza cuando, en ese
     instante:
       - h_rel <= h_commit + --rt-tol-h, e_xy <= --commit-tol-xy, v_rel_xy <= --commit-tol-vxy;
       - el pad no baja rapido (vz_pad >= -(--rt-vz-pad-min)) y |a_pad| <= --rt-a-pad-max;
       - la velocidad relativa vertical PREVISTA al contacto (estado actual del Kalman propagado
         con el mismo modelo ca/Singer, sin periodos, y la respuesta vertical del dron:
         --rt-retardo-z, --rt-tau-z) es <= --rt-v-contacto.
     Si no se cumple, el dron sostiene h_rel = h_commit siguiendo al pad y reevalua en el ciclo
     siguiente (no aborta ni sube). Tras --rt-t-relajar s esperando, el limite de v_rel sube
     --rt-relajar m/s por segundo hasta --rt-v-contacto-max (nunca mas que eso).
     Los abortos de seguridad de aterrizaje_pd_ff.py no cambian (pad perdido, e_xy grande,
     altura del EKF no creible, telemetria vieja, sin ventana X-Y en --t-espera-xy).
  4. Contacto: la deteccion es la de aterrizaje_pd_ff.py. --rt-corte-empuje manda empuje 0 (la
     tasa de descenso maxima en GUIDED_NOGPS) desde que, en el compromiso, h_rel <= --rt-h-corte
     y en el instante del contacto, para que el dron no rebote con la plataforma.
  5. --sync-modo fase (y los demas) quedan EXACTAMENTE como en aterrizaje_pd_ff.py (A/B).
  6. Registro: columnas extra al final del CSV del intento (rt_*) y en resumen.csv
     (modo_aterrizaje, rt_n_comp, rt_motivo, rt_t_ventana, rt_v_rel_prev, rt_a_pad, ...).
  7. Ajuste del lazo vertical (vuelos reales del 23 nov, sesiones 125-128: 5/5 aterrizajes pero
     5 abortos por oscilacion vertical y v_rel al contacto de -0.42 y -0.53 m/s):
       - la vz estimada del pad absorbe el error entre la camara y la vz del EKF (llego a -0.26
         m/s con el pad casi quieto) y, con feedforward 1, mandaba bajar a -0.75 m/s a 0.6 m.
         --rt-v-ff-max acota la vz (y la prediccion) del pad que entra al lazo y --rt-k-ff-vel
         baja a 0.5;
       - --rt-kpos-z: P de altura de la cascada (antes wn_z/(2 zeta_z) = 1.22 1/s). Respuesta
         vertical medida en el F450: ~0.34 s de retardo + 0.3 s de constante de tiempo;
       - limite de velocidad de acercamiento al pad aplicado AL COMANDO (en enviar_actitud):
         vz >= vz_pad - clip(h_rel / --rt-t-frenado, --rt-v-toque, --rt-v-bajada-max).
         Evita las bajadas a -0.85 m/s y el contacto rapido cuando h_ref se adelanta al dron;
       - --rt-retardo-z / --rt-tau-z (prediccion de la ventana) = los medidos.
     Todo esto solo con --sync-modo tiempo_real. Para volver al comportamiento del 23 nov:
       --rt-k-ff-vel 1 --rt-v-ff-max 0 --rt-kpos-z 0 --rt-v-bajada-max 0 --rt-retardo-z 0.3 --rt-tau-z 0.5
  8. Contacto con el dron ya posado (vuelos del 24 nov, 121045 y 121509): al tocar, la camara
     deja de ver el pad y el Kalman de Z, sin mediciones, siguio moviendo el pad hacia abajo
     (-0.15 m/s): h_est subio de 2 a 45 cm, e_xy hasta 2 m, y el control mando bajar 2.6-3.1 s
     con el dron en el pad hasta el contacto por tiempo. Ahora (VentanaContacto.revisar_posado):
     en el compromiso, si el dron bajaba, esta a h_rel < --rt-posado-h y la vz del EKF se queda
     en |vz| < --rt-posado-v durante --rt-posado-t mandandole bajar, el pad se fija a la altura
     de las patas (Z del Kalman, vz 0) y el contacto del paquete sale en el ciclo siguiente.
     Sin esta deteccion: --rt-posado-t 0.
  9. Desarme automatico al aterrizar (24 nov). Con salida actitud el paquete usa --al-tocar
     piloto: al contacto deja el dron nivelado empujando hacia abajo hasta que el piloto lo
     desarma. Ahora, en ese mismo sostener, el script desarma (MAV_CMD_COMPONENT_ARM_DISARM
     forzado) cuando la vz del EKF lleva --rt-desarmar-t s en |vz| < --rt-desarmar-v con
     telemetria fresca, es decir, con el dron quieto en el pad. Si el contacto se declaro con el
     dron aun en el aire, sigue bajando y no desarma hasta que se detiene. Si en 5 intentos no
     se desarma, queda como antes (DESARMA DESDE EL RADIO). Sin desarme: --rt-desarmar-t 0.

Uso:
  Gazebo:  /usr/bin/python3 scripts/aterrizaje_tiempo_real.py <opciones de aterrizaje_pd_ff.py>
           --sync --sync-modo tiempo_real [--rt-...]
  Pi:      python3 real/aterrizaje_f450.py --volar --tiempo-real      (o dron_real.sh volar-rt)
  Offline: tools/prueba_offline.py ... -- --sync-modo tiempo_real
Desde Python: import aterrizaje_tiempo_real; aterrizaje_tiempo_real.instalar(apf)
(reemplaza apf.argumentos y apf.Aterrizaje; sin --sync-modo tiempo_real todo es como antes).
"""
import argparse
import collections
import contextlib
import csv as _csv
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aterrizaje_pd_ff as apf          # noqa: E402

MODO = "tiempo_real"
PERIODO_HB = 0.2                        # HEARTBEAT de GCS a 5 Hz para el failsafe del Pixhawk
POSADO_CMD = 0.05                       # (8) vz comandada <= -esto: se le manda bajar [m/s]
POSADO_V_ANTES = 0.12                   # (8) antes de quedarse quieto bajaba a mas de esto [m/s]
POSADO_MARGEN = 0.002                   # (8) pad 2 mm sobre las patas: h_est <= 0 = contacto
_BASE = apf.Aterrizaje                  # clase original (antes de instalar)
_ARGUMENTOS = apf.argumentos
_AGREGAR_RESUMEN = apf.agregar_resumen

CAMPOS_RT = ["modo_aterrizaje", "rt_n_comp", "rt_motivo", "rt_t_ventana", "rt_v_rel_prev",
             "rt_t_contacto_prev", "rt_a_pad", "rt_vz_pad", "rt_v_rel_medida", "rt_modelo_z"]
COLS_LOG = ["rt_ok", "rt_cod", "rt_v_rel_prev", "rt_t_contacto_prev", "rt_v_lim", "rt_corte",
            "rt_plat_aU_kf", "rt_comp", "rt_lim_vz"]


# ==========================================================================
# Estimador sin frecuencia: Singer (aceleracion con correlacion exponencial)
# ==========================================================================
class AxisSinger(apf.AxisKF):
    """Eje (p, v, a) con a' = -a / tau + ruido blanco (Singer, 1970). A diferencia de 'ca', la
    aceleracion estimada vuelve a 0 con la constante tau: la prediccion queda acotada y sigue un
    oleaje irregular sin suponer periodo. sigma_a = desviacion estacionaria de la aceleracion."""

    def __init__(self, tau, sigma_a):
        super().__init__("ca", 0.0)
        self.model = "singer"
        self.alfa = 1.0 / max(tau, 1e-3)
        self.sigma_a = sigma_a
        self._q_cache = {}

    def F(self, dt):
        al = self.alfa
        e = math.exp(-al * dt)
        return np.array([[1.0, dt, (al * dt - 1.0 + e) / (al * al)],
                         [0.0, 1.0, (1.0 - e) / al],
                         [0.0, 0.0, e]])

    def Q(self, dt):
        """Q = 2 alfa sigma_a^2 int_0^dt g(s) g(s)^T ds, g = columna 3 de F(s) (Simpson)."""
        clave = round(dt, 4)
        Q = self._q_cache.get(clave)
        if Q is not None:
            return Q
        n = 8
        s = np.linspace(0.0, max(dt, 0.0), n + 1)
        al = self.alfa
        g = np.stack([(al * s - 1.0 + np.exp(-al * s)) / (al * al),
                      (1.0 - np.exp(-al * s)) / al, np.exp(-al * s)], axis=1)
        w = np.ones(n + 1)
        w[1:-1:2], w[2:-1:2] = 4.0, 2.0
        integ = np.einsum("k,ki,kj->ij", w, g, g) * (dt / n / 3.0)
        Q = 2.0 * al * self.sigma_a ** 2 * integ
        if len(self._q_cache) < 400:
            self._q_cache[clave] = Q
        return Q

    def init_state(self, z, r):
        self.x = np.array([z, 0.0, 0.0])
        self.P = np.diag([r, 0.3, self.sigma_a ** 2])

    def acc_de(self, x):
        return x[2]


class PlatformKFTR(apf.PlatformKF):
    """PlatformKF con frenar_z tambien para 'singer' (sin mediciones: a = 0, v acotada) y, con
    v_ff_max > 0, la prediccion de Z que usa el lazo (adelantado) acotada: |vz| <= v_ff_max y el
    desplazamiento predicho escalado igual. El filtro no cambia (solo lo que entra al control)."""

    v_ff_max = 0.0

    def adelantado(self, L):
        p, v, a = super().adelantado(L)
        vmax = self.v_ff_max
        if vmax > 0 and abs(v[2]) > vmax:
            p, v, a = p.copy(), v.copy(), a.copy()
            k = vmax / abs(v[2])
            p[2] = self.p[2] + (p[2] - self.p[2]) * k
            v[2] *= k
            a[2] = 0.0
        return p, v, a

    def frenar_z(self, vmax):
        k = self.ax[2]
        if k.model in ("ca", "singer"):
            k.x[2] = 0.0
            k.x[1] = min(max(k.x[1], -vmax), vmax)


# ==========================================================================
# Ventana de contacto evaluada en cada ciclo
# ==========================================================================
class VentanaContacto:
    """Toma el lugar de SincroContacto (self.cresta) en Aterrizaje._lazo: observar() se llama en
    cada ciclo, empezar() al llegar a h_commit y listo() en cada ciclo de la espera a h_commit.
    No usa frecuencia ni fase: solo el estado actual del Kalman y del dron."""

    def __init__(self, at, a):
        self.at = at
        self.a = a
        self.cmds = collections.deque(maxlen=200)     # (t_sim, vz comandada) [m/s, arriba +]
        self.reiniciar()

    def reiniciar(self):
        self.t0 = None
        self.en_comp = False
        self.h_rel = math.nan
        self.v_rel_d = math.nan
        self.ult = dict(ok=0, cod="", v_rel=math.nan, t_c=math.nan, v_lim=math.nan,
                        a_pad=math.nan, vz_pad=math.nan, motivo="")
        self.corte = False
        self.n_lim = 0
        self.lim_ult = 0
        self.vds = collections.deque(maxlen=60)     # (t_sim, vz del dron del EKF) [m/s, arriba +]
        self.t_quieto = None
        self.posado = False

    # --- contacto con el dron ya posado (8) ---
    def revisar_posado(self, t):
        """En el compromiso, el dron bajaba (vz del EKF < -V_ANTES en los 0.6 s previos), cerca del
        pad (h_rel < --rt-posado-h) y su vz se queda en |vz| < --rt-posado-v durante --rt-posado-t
        aunque se le sigue mandando bajar: esta posado. Entonces el pad esta a la altura de las
        patas: Z del Kalman = altura del dron, vz y a = 0 (en cada ciclo desde ahi). Asi el
        contacto de aterrizaje_pd_ff.py (h_est <= h_contacto) sale en el ciclo siguiente."""
        a = self.a
        kf = self.at.kf
        if a.rt_posado_t <= 0 or not self.en_comp or not kf.ini[2]:
            return
        est = self.at.veh.estado(t)
        if est is None:
            return
        pos, vel, _ = est
        p_d = -pos[2] - self.at.alt_patas
        v_d = -vel[2]
        self.vds.append((t, v_d))
        k = kf.ax[2]
        if not self.posado:
            vz_cmd = self.cmds[-1][1] if self.cmds else 0.0
            if abs(v_d) >= a.rt_posado_v or vz_cmd > -POSADO_CMD:
                self.t_quieto = None
                return
            if self.t_quieto is None:
                h = p_d - float(k.x[0])
                bajaba = any(v < -POSADO_V_ANTES for tt, v in self.vds if t - 0.6 <= tt < t)
                if not (bajaba and h < a.rt_posado_h):
                    return
                self.t_quieto = t
            if t - self.t_quieto < a.rt_posado_t:
                return
            self.posado = True
            print(f"  posado: vz del EKF {v_d:+.2f} m/s durante {t - self.t_quieto:.2f} s mandando "
                  f"{vz_cmd:+.2f} m/s; h_rel estimada {p_d - float(k.x[0]):+.3f} m -> pad a la "
                  f"altura del dron", flush=True)
        k.x = np.array([p_d + POSADO_MARGEN, 0.0, 0.0])

    # --- limite de acercamiento aplicado al comando (7) ---
    def v_acerc_max(self, h, v_rel=None):
        """|v_rel| de acercamiento permitida a la altura relativa h [m/s] (inf = sin limite).
        (10) Con --rt-t-prev T > 0 y la velocidad relativa actual v_rel (< 0 = acercandose), la
        altura que se usa es la prevista dentro de T s, h + v_rel T: el dron responde ~0.6 s
        tarde al comando vertical y el limite evaluado en la altura actual frenaba tarde."""
        a = self.a
        if a.rt_v_bajada_max <= 0:
            return math.inf
        T = getattr(a, "rt_t_prev", 0.0)
        if T > 0 and v_rel is not None and math.isfinite(v_rel) and v_rel < 0:
            h = max(h + v_rel * T, 0.0)
        v = h / a.rt_t_frenado if a.rt_t_frenado > 0 else a.rt_v_bajada_max
        return min(max(v, a.rt_v_toque), a.rt_v_bajada_max)

    def vz_pad_ff(self, vz):
        vmax = self.a.rt_v_ff_max
        return min(max(vz, -vmax), vmax) if vmax > 0 else vz

    def limitar(self, vz):
        """vz comandada [m/s, arriba +] -> acotada para no acercarse al pad mas rapido que
        v_acerc_max(h_rel)."""
        self.lim_ult = 0
        if not self.at.kf.init or not math.isfinite(self.h_rel):
            return vz
        vmin = self.vz_pad_ff(float(self.at.kf.v[2])) - self.v_acerc_max(self.h_rel, self.v_rel_d)
        if vz < vmin:
            self.lim_ult = 1
            self.n_lim += 1
            return vmin
        return vz

    # --- interfaz de SincroContacto ---
    def observar(self, t, z):
        self.revisar_posado(t)
        self._evaluar(t)
        if self.en_comp and math.isfinite(self.h_rel) and self.h_rel > self.a.h_commit + 0.15:
            self.en_comp = False           # el compromiso aborto y el dron volvio a subir
        self.corte = bool(self.a.rt_corte_empuje and self.en_comp and
                          math.isfinite(self.h_rel) and self.h_rel <= self.a.rt_h_corte)

    def empezar(self, t, z):
        self.t0 = t
        self.en_comp = False

    def listo(self, t, z, vz):
        u = self.ult
        ok = bool(u["ok"])
        if ok:
            self.en_comp = True
            espera = t - self.t0 if self.t0 is not None else 0.0
            u["motivo"] = (f"ventana: v_rel prevista {u['v_rel']:+.2f} m/s (lim {u['v_lim']:.2f}) "
                           f"en {u['t_c']:.2f} s, vz_pad {u['vz_pad']:+.2f} m/s, a_pad "
                           f"{u['a_pad']:+.2f} m/s^2, espera {espera:.1f} s")
            self.at._rt_registrar_inicio(t, espera, u)
            return True, u["motivo"]
        return False, None

    def pico_a_pico(self):
        return 0.0

    # --- evaluacion ---
    def v_lim(self, t):
        a = self.a
        if self.t0 is None:
            return a.rt_v_contacto
        extra = max(0.0, t - self.t0 - a.rt_t_relajar) * a.rt_relajar
        return min(a.rt_v_contacto + extra, max(a.rt_v_contacto, a.rt_v_contacto_max))

    def _evaluar(self, t):
        at, a = self.at, self.a
        u = self.ult
        kz = at.kf.ax[2]
        est = at.veh.estado(t)
        if not at.kf.init or est is None:
            u.update(ok=0, cod="sin_estado")
            return
        pos, vel, _ = est
        p_d = -pos[2] - at.alt_patas
        v_d = -vel[2]
        pp, vp = at.kf.p, at.kf.v
        h_rel = p_d - pp[2]
        self.h_rel = h_rel
        a_pad = float(kz.acc)
        vz_pad = float(vp[2])
        self.v_rel_d = v_d - vz_pad          # velocidad relativa actual (para --rt-t-prev)
        cerca = h_rel <= a.h_commit + a.rt_tol_h + 0.20
        v_rel, t_c = self.prever(t, kz, p_d, v_d) if cerca else (math.nan, math.nan)
        lim = self.v_lim(t)
        e_xy = math.hypot(pp[0] - (0.0 if at.relativo else pos[0]),
                          pp[1] - (0.0 if at.relativo else pos[1]))
        v_xy = math.hypot(vp[0] - (0.0 if at.relativo else vel[0]),
                          vp[1] - (0.0 if at.relativo else vel[1]))
        if h_rel > a.h_commit + a.rt_tol_h:
            cod = "alto"
        elif e_xy > a.commit_tol_xy or v_xy > a.commit_tol_vxy:
            cod = "xy"
        elif a.rt_exy_prev > 0 and math.isfinite(t_c) and math.hypot(
                pp[0] - (0.0 if at.relativo else pos[0]) + (vp[0] - (0.0 if at.relativo else vel[0])) * t_c,
                pp[1] - (0.0 if at.relativo else pos[1]) + (vp[1] - (0.0 if at.relativo else vel[1])) * t_c) \
                > a.rt_exy_prev:
            cod = "xy_prev"      # (12) el error X-Y previsto al contacto pasa del limite
        elif vz_pad < -a.rt_vz_pad_min:
            cod = "pad_baja"
        elif abs(a_pad) > a.rt_a_pad_max:
            cod = "pad_acel"
        elif not math.isfinite(v_rel) or abs(v_rel) > lim:
            cod = "v_rel"
        else:
            cod = "ok"
        u.update(ok=int(cod == "ok"), cod=cod, v_rel=v_rel, t_c=t_c, v_lim=lim,
                 a_pad=a_pad, vz_pad=vz_pad)

    def _vz_cmd_en(self, t):
        """vz comandada en el instante t (historial de enviar_actitud), o None."""
        mejor = None
        for tc, vz in reversed(self.cmds):
            if tc <= t:
                return vz
            mejor = vz
        return mejor

    def prever(self, t, kz, p_d, v_d):
        """Simula el compromiso desde el estado ACTUAL: plataforma con su modelo (ca o Singer,
        propagacion cerrada, sin periodos), referencia h_commit - v_commit s, ley del lazo
        (feedforward de velocidad con --adelanto-z, P de altura relativa, limite de
        acercamiento) y respuesta vertical del dron de primer orden con retardo.
        -> (v_rel al contacto, tiempo al contacto); sin contacto en el horizonte, (v_rel al
        final, nan)."""
        at, a = self.at, self.a
        ds = 0.04
        H = a.rt_horizonte if a.rt_horizonte > 0 else a.h_commit / a.v_commit + 1.0
        L = at.adelanto_z
        kpos = a.wn_z / (2.0 * a.zeta_z)
        vmax_p = a.rt_v_plat_max
        p0, v0, a0 = (float(x) for x in kz.x[:3])
        if kz.model == "singer":
            al = kz.alfa

            def plat(s):
                e = math.exp(-al * s)
                return p0 + v0 * s + a0 * (al * s - 1.0 + e) / (al * al), v0 + a0 * (1.0 - e) / al
        else:                                   # ca

            def plat(s):
                return p0 + v0 * s + 0.5 * a0 * s * s, v0 + a0 * s
        ret, tau = max(a.rt_retardo_z, 0.0), max(a.rt_tau_z, 0.02)
        pend = collections.deque()              # comandos emitidos aun no aplicados (retardo)
        hist_ok = at.actitud and len(self.cmds) > 0
        v, p, s, vp = v_d, p_d, 0.0, v0
        u_ant = None
        v_baja = at.v_baja or 1.5
        while s <= H + 1e-9:
            pp, vp = plat(s)
            ppl, vpl = plat(s + L)
            vp = max(-vmax_p, min(vmax_p, vp))
            vpl = max(-vmax_p, min(vmax_p, vpl))
            h = p - pp
            if h <= a.h_contacto:
                return v - vp, s
            h_ref = max(a.h_commit - a.v_commit * s, -0.10)
            vc = at.k_ff_vel * self.vz_pad_ff(vpl) - a.v_commit + kpos * (ppl + h_ref - p)
            if not a.sin_limite:
                vc = max(vc, vp - max((h - a.seg_h_min) / a.seg_t, a.seg_v_contacto))
            vc = max(vc, self.vz_pad_ff(vp) - self.v_acerc_max(h, v - vp))
            if a.rt_corte_empuje and h <= a.rt_h_corte:
                vc = -v_baja
            pend.append((s + ret, max(-a.v_max_z, min(a.v_max_z, vc))))
            while pend and pend[0][0] <= s + 1e-9:
                u_ant = pend.popleft()[1]
            u = u_ant
            if u is None:                       # dentro del retardo: lo ya mandado
                u = self._vz_cmd_en(t + s - ret) if hist_ok else None
                u = v if u is None else u
            v += (u - v) * min(1.0, ds / tau)
            p += v * ds
            s += ds
        return v - vp, math.nan


# ==========================================================================
# Aterrizaje con el modo nuevo
# ==========================================================================
class AterrizajeTR(_BASE):
    """Aterrizaje de aterrizaje_pd_ff.py; con --sync-modo tiempo_real cambia el estimador de Z,
    la sincronia (ventana en cada ciclo) y el registro. Con otro modo es la clase original."""

    def __init__(self, a, entradas, veh):
        self.tr = getattr(a, "sync_modo", "") == MODO
        if self.tr:
            a.sync = True
            a.estimador = "ca"              # nunca 'auto': Z no pasa al armonico
            if a.rt_q_z is not None:
                a.q_ca = a.rt_q_z
            if a.k_ff_vel is None:
                a.k_ff_vel = a.rt_k_ff_vel
            if a.rt_v_bajada is not None:
                a.v_descend = a.rt_v_bajada
            if a.rt_v_commit is not None:
                a.v_commit = a.rt_v_commit
            if a.rt_kpos_z > 0:              # Kpos = wn_z / (2 zeta_z) en la cascada
                a.wn_z = 2.0 * a.zeta_z * a.rt_kpos_z
            self.vent = VentanaContacto(self, a)
            self.rt_inicios = []
        super().__init__(a, entradas, veh)
        self._envolver_vehiculo()

    # --- (11) escala por marcador aprendida en linea ---
    def _medicion(self, t_img, x, att, d, ejes=(0, 1, 2)):
        """(11) Con --rt-escala-marcador: corrige la distancia de cada clase de marcador (ID 2,
        anillo) a la escala del ID 1. En los vuelos del 24 nov, al pasar del ID 1 al ID 2 la
        distancia caia 5.2 % (anillo 3.2 %): el Kalman lo veia como un movimiento del pad y el
        dron aceleraba hacia abajo cerca del contacto. En cada cambio de clase entre dos cuadros
        seguidos (< 0.1 s), la razon entre la distancia nueva y la anterior (corregida y llevada
        al instante nuevo con la velocidad relativa) actualiza la escala de la clase nueva
        (promedio exponencial, 0.2; razones fuera de 0.85-1.15 se ignoran). Las escalas se
        conservan entre intentos del mismo proceso."""
        a = self.a
        if not (self.tr and getattr(a, "rt_escala_marcador", 0)):
            return super()._medicion(t_img, x, att, d, ejes)
        i = str(d.get("id"))
        cls = i if i in ("1", "2") else "anillo"
        if not hasattr(self, "_escala"):
            self._escala = {"1": 1.0, "2": 1.0, "anillo": 1.0}
            self._escala_n = {"2": 0, "anillo": 0}
            self._esc_ult = None
        pc = np.asarray(d["punto_cv"], float)
        h_raw = float(pc[2])
        if 2 in ejes:                       # una vez por deteccion (la Z llega despues de X-Y)
            u = self._esc_ult
            if u is not None and cls != u[1] and cls != "1" and 0 < t_img - u[0] < 0.1:
                v_rel = getattr(self.vent, "v_rel_d", math.nan)
                h_prev = u[2] + (v_rel * (t_img - u[0]) if math.isfinite(v_rel) else 0.0)
                if h_prev > 0.05:
                    r = h_raw / h_prev
                    if 0.85 < r < 1.15:
                        self._escala[cls] += 0.2 * (r - self._escala[cls])
                        self._escala_n[cls] += 1
            elif u is not None and cls == "1" and u[1] != "1" and 0 < t_img - u[0] < 0.1:
                # de vuelta al ID 1: la razon inversa corrige la clase que se dejaba
                v_rel = getattr(self.vent, "v_rel_d", math.nan)
                h_prev = u[2] + (v_rel * (t_img - u[0]) if math.isfinite(v_rel) else 0.0)
                if h_prev > 0.05:
                    r = u[3] / max(h_raw - (v_rel * (t_img - u[0]) if math.isfinite(v_rel) else 0.0), 1e-3)
                    if 0.85 < r < 1.15:
                        self._escala[u[1]] += 0.2 * (r - self._escala[u[1]])
                        self._escala_n[u[1]] += 1
            self._esc_ult = (t_img, cls, h_raw / self._escala[cls], h_raw)
        k = self._escala[cls]
        if k != 1.0:
            d = dict(d)
            d["punto_cv"] = pc / k
        return super()._medicion(t_img, x, att, d, ejes)

    # --- estimador y sincronia ---
    def _reiniciar_estimacion(self):
        super()._reiniciar_estimacion()
        if not self.tr:
            return
        a = self.a
        with self.lock:
            self.kf.__class__ = PlatformKFTR
            if a.rt_modelo_z == "singer":
                self.kf.ax[2] = AxisSinger(a.rt_tau_singer, a.rt_sigma_a)
                self.kf.ini[2] = False
            self.kf.v_ff_max = max(a.rt_v_ff_max, 0.0)
            self.vent.reiniciar()
            self.cresta = self.vent

    def _envolver_vehiculo(self):
        """En todos los modos: HEARTBEAT de GCS a 5 Hz mientras se comanda (lo usa el failsafe del
        Pixhawk, dron_real_prueba/pixhawk/failsafe_pi.lua, para saber que la Pi vive). Con
        tiempo_real ademas: historial de la vz comandada (prediccion) y corte de empuje."""
        veh = self.veh
        if not hasattr(veh, "enviar_actitud"):
            return
        orig = veh.enviar_actitud
        at = self
        hb = dict(t=0.0)
        conex = getattr(veh, "m", None)
        lock = getattr(veh, "lock_tx", None)
        con_hb = conex is not None and lock is not None and hasattr(conex, "mav")

        def latido():
            ahora = time.monotonic()
            if ahora - hb["t"] < PERIODO_HB:
                return
            hb["t"] = ahora
            try:
                with lock:
                    conex.mav.heartbeat_send(6, 8, 0, 0, 0)     # MAV_TYPE_GCS, AUTOPILOT_INVALID
            except Exception:              # noqa: BLE001  el latido nunca detiene el control
                pass

        def enviar_actitud(roll, pitch, yaw, thrust):
            if con_hb:
                latido()
            if at.tr:
                vs, vb = at.v_sube or 2.5, at.v_baja or 1.5
                if at.vent.corte:
                    thrust = 0.0
                else:
                    vz = (thrust - 0.5) * 2.0 * (vs if thrust >= 0.5 else vb)
                    vz_l = at.vent.limitar(vz)
                    if vz_l != vz:
                        thrust = min(max(0.5 + 0.5 * vz_l / (vs if vz_l >= 0 else vb), 0.0), 1.0)
                vz = (thrust - 0.5) * 2.0 * (vs if thrust >= 0.5 else vb)
                t = at.ent.t_sim()
                if t is not None:
                    at.vent.cmds.append((t, vz))
            return orig(roll, pitch, yaw, thrust)

        veh.enviar_actitud = enviar_actitud

    def _sostener_contacto(self, yaw):
        """(9) Como el del paquete (nivelado, empujando hacia abajo) y ademas desarma cuando la
        vz del EKF confirma que el dron esta quieto en el pad."""
        a = self.a
        if not (self.tr and a.rt_desarmar_t > 0):
            return super()._sostener_contacto(yaw)
        veh, ent = self.veh, self.ent
        print(f"CONTACTO: nivelado y empujando hacia abajo; desarmo cuando la vz del EKF quede en "
              f"|vz| < {a.rt_desarmar_v:.2f} m/s durante {a.rt_desarmar_t:.1f} s "
              f"(el piloto puede desarmar o cambiar de modo en cualquier momento).", flush=True)
        t_quieto, n_env, t_env, t_aviso = None, 0, 0.0, time.monotonic()
        try:
            while veh.armado and veh.modo == self.modo_esperado:
                veh.enviar_actitud(0.0, 0.0, yaw, 0.0)
                ahora = time.monotonic()
                t = ent.t_sim()
                est = veh.estado(t) if t is not None else None
                edad = veh.edad_telemetria(t) if t is not None else math.inf
                vz = -float(est[1][2]) if est is not None else math.nan
                if math.isfinite(vz) and abs(vz) < a.rt_desarmar_v and edad < 0.3:
                    t_quieto = ahora if t_quieto is None else t_quieto
                else:
                    t_quieto = None
                if t_quieto is not None and ahora - t_quieto >= a.rt_desarmar_t and \
                        n_env < 5 and ahora - t_env > 0.3:
                    if n_env == 0:
                        print(f"  quieto {ahora - t_quieto:.1f} s (vz {vz:+.2f} m/s): DESARMO",
                              flush=True)
                    veh.desarmar_forzado()
                    n_env, t_env = n_env + 1, ahora
                    if n_env == 5:
                        print("  no se desarmo tras 5 intentos: DESARMA DESDE EL RADIO", flush=True)
                if ahora - t_aviso > 2.0:
                    print(f"  ... esperando desarme (vz {vz:+.2f} m/s)", flush=True)
                    t_aviso = ahora
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("Interrumpido: dejo de mandar comandos (ArduPilot aplica GUID_TIMEOUT).")
        print("Desarmado o fuera de GUIDED_NOGPS: el script termina.")

    def _rt_registrar_inicio(self, t, espera, u):
        self.rt_inicios.append(dict(t=t, espera=espera, v_rel=u["v_rel"], t_c=u["t_c"],
                                    a_pad=u["a_pad"], vz_pad=u["vz_pad"], motivo=u["motivo"],
                                    modelo=self.kf.ax[2].model))

    # --- lazo: el de aterrizaje_pd_ff.py con columnas y campos extra ---
    def _lazo(self):
        if not self.tr:
            with _resumen_con(lambda fila: fila.update(modo_aterrizaje=_modo_txt(self.a))):
                return super()._lazo()
        vent = self.vent

        def extra():
            u = vent.ult
            return [u["ok"], u["cod"], f"{u['v_rel']:.3f}", f"{u['t_c']:.2f}", f"{u['v_lim']:.2f}",
                    int(vent.corte), f"{u['a_pad']:.4f}", int(vent.en_comp), vent.lim_ult]

        def completar(fila):
            ins = self.rt_inicios
            ult = ins[-1] if ins else {}
            fila.update(modo_aterrizaje=MODO, rt_n_comp=len(ins),
                        rt_motivo=" | ".join(f"{x['t']:.1f}s {x['motivo']}" for x in ins),
                        rt_t_ventana=_r(ult.get("espera"), 2),
                        rt_v_rel_prev=_r(ult.get("v_rel"), 3),
                        rt_t_contacto_prev=_r(ult.get("t_c"), 2),
                        rt_a_pad=_r(ult.get("a_pad"), 4), rt_vz_pad=_r(ult.get("vz_pad"), 3),
                        rt_v_rel_medida=fila.get("v_rel_est", ""),
                        rt_modelo_z=self.kf.ax[2].model)

        with _csv_con_columnas(COLS_LOG, extra), _resumen_con(completar):
            return super()._lazo()


def _r(x, n):
    return "" if x is None or not math.isfinite(x) else round(x, n)


def _modo_txt(a):
    return (a.sync_modo if a.sync else "sin_sync") if hasattr(a, "sync_modo") else ""


class _CsvShim:
    """Modulo csv para aterrizaje_pd_ff durante el lazo: writer() agrega columnas al final."""

    def __init__(self, cols, extra):
        self.cols, self.extra = cols, extra

    def __getattr__(self, nombre):
        return getattr(_csv, nombre)

    def writer(self, f, *args, **kw):
        w = _csv.writer(f, *args, **kw)
        shim = self

        class _W:
            primera = True

            def writerow(self, fila):
                if _W.primera:
                    _W.primera = False
                    return w.writerow(list(fila) + shim.cols)
                try:
                    ext = shim.extra()
                except Exception:          # el registro nunca detiene el control
                    ext = [""] * len(shim.cols)
                return w.writerow(list(fila) + ext)

            def __getattr__(self, nombre):
                return getattr(w, nombre)

        return _W()


@contextlib.contextmanager
def _csv_con_columnas(cols, extra):
    previo = apf.csv
    apf.csv = _CsvShim(cols, extra)
    try:
        yield
    finally:
        apf.csv = previo


@contextlib.contextmanager
def _resumen_con(completar):
    previo = apf.agregar_resumen

    def agregar(ruta, fila):
        try:
            completar(fila)
        except Exception as e:             # noqa: BLE001
            print(f"(tiempo real: no pude completar el resumen: {e})")
        return previo(ruta, fila)

    apf.agregar_resumen = agregar
    try:
        yield
    finally:
        apf.agregar_resumen = previo


# ==========================================================================
# Linea de comandos
# ==========================================================================
def parser_rt():
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False,
                                 description="Opciones del modo tiempo real")
    g = ap.add_argument_group("aterrizaje en tiempo real (--sync-modo tiempo_real)")
    g.add_argument("--tiempo-real", action="store_true",
                   help="atajo de --sync --sync-modo tiempo_real")
    g.add_argument("--rt-modelo-z", choices=["singer", "ca"], default="singer",
                   help="modelo de Z de la plataforma (nunca armonico)")
    g.add_argument("--rt-tau-singer", type=float, default=1.5,
                   help="Singer: correlacion de la aceleracion de la plataforma [s]")
    g.add_argument("--rt-sigma-a", type=float, default=0.4,
                   help="Singer: desviacion de la aceleracion de la plataforma [m/s^2]")
    g.add_argument("--rt-q-z", type=float, default=None,
                   help="ca: densidad del jerk [m^2/s^5] (por defecto --q-ca)")
    g.add_argument("--rt-k-ff-vel", type=float, default=0.5,
                   help="feedforward de velocidad del pad en Z si no se da --k-ff-vel "
                        "(1.0 hasta el 23 nov)")
    g.add_argument("--rt-v-ff-max", type=float, default=0.15,
                   help="|vz| maxima del pad que entra al lazo (feedforward y prediccion) [m/s]; "
                        "0 = sin acotar (hasta el 23 nov)")
    g.add_argument("--rt-kpos-z", type=float, default=0.8,
                   help="P de altura de la cascada [1/s] (fija wn_z = 2 zeta_z kpos); 0 = el de "
                        "--wn-z/--zeta-z (1.22, hasta el 23 nov)")
    g.add_argument("--rt-v-bajada-max", type=float, default=0.45,
                   help="limite del comando: |v_rel| de acercamiento maxima [m/s]; 0 = sin "
                        "limite (hasta el 23 nov)")
    g.add_argument("--rt-v-toque", type=float, default=0.25,
                   help="limite del comando cerca del contacto [m/s]")
    g.add_argument("--rt-exy-prev", type=float, default=0.0,
                   help="(12) la ventana tambien exige |e_xy + v_rel_xy t_contacto| <= esto [m] (error X-Y "
                        "previsto al tocar con la velocidad relativa actual); 0 = no (hasta el 25 nov)")
    g.add_argument("--rt-escala-marcador", type=int, default=0,
                   help="(11) 1 = corregir en linea la escala del ID 2 y del anillo a la del ID 1 "
                        "(saltos de distancia al cambiar de marcador); 0 = no (hasta el 25 nov)")
    g.add_argument("--rt-t-prev", type=float, default=0.0,
                   help="(10) limite de acercamiento con la altura prevista dentro de esto [s] "
                        "(h + v_rel T); 0 = con la altura actual (hasta el 25 nov)")
    g.add_argument("--rt-t-frenado", type=float, default=0.8,
                   help="limite del comando: |v_rel| <= h_rel / esto (entre --rt-v-toque y "
                        "--rt-v-bajada-max) [s]")
    g.add_argument("--rt-v-bajada", type=float, default=None,
                   help="velocidad de bajada de h_rel_ref [m/s] (por defecto --v-descend)")
    g.add_argument("--rt-v-commit", type=float, default=0.25,
                   help="velocidad de bajada en el compromiso en este modo [m/s] (reemplaza "
                        "--v-commit; con 0.35 la v_rel prevista con el pad quieto ya es ~0.42)")
    g.add_argument("--rt-tol-h", type=float, default=0.05,
                   help="h_rel <= h_commit + esto para abrir la ventana [m]")
    g.add_argument("--rt-vz-pad-min", type=float, default=0.10,
                   help="la ventana exige vz_pad >= -esto [m/s]")
    g.add_argument("--rt-a-pad-max", type=float, default=0.6,
                   help="la ventana exige |a_pad| <= esto [m/s^2]")
    g.add_argument("--rt-v-contacto", type=float, default=0.35,
                   help="|v_rel| prevista al contacto maxima [m/s]")
    g.add_argument("--rt-t-relajar", type=float, default=10.0,
                   help="s esperando en la ventana tras los que el limite de v_rel empieza a subir")
    g.add_argument("--rt-relajar", type=float, default=0.02,
                   help="aumento del limite de v_rel por s despues de --rt-t-relajar [m/s^2]")
    g.add_argument("--rt-v-contacto-max", type=float, default=0.50,
                   help="tope del limite relajado de v_rel [m/s] (criterio 0.6)")
    g.add_argument("--rt-horizonte", type=float, default=0.0,
                   help="horizonte de la prediccion [s] (0 = h_commit / v_commit + 1 s)")
    g.add_argument("--rt-retardo-z", type=float, default=0.34,
                   help="retardo de la respuesta vertical del dron (vz comandada -> vz) [s] "
                        "(medido en el F450 el 23 nov: 0.32-0.36)")
    g.add_argument("--rt-tau-z", type=float, default=0.30,
                   help="constante de tiempo de la respuesta vertical del dron [s] (medida: 0.25-0.40)")
    g.add_argument("--rt-v-plat-max", type=float, default=0.5,
                   help="|vz| maxima creible de la plataforma en la prediccion [m/s]")
    g.add_argument("--rt-corte-empuje", action="store_true",
                   help="empuje 0 en el compromiso desde h_rel <= --rt-h-corte (y al contacto)")
    g.add_argument("--rt-h-corte", type=float, default=0.03,
                   help="altura relativa del corte de empuje [m]")
    g.add_argument("--rt-posado-t", type=float, default=0.3,
                   help="contacto con el dron posado: s con la vz del EKF ~0 mandando bajar; "
                        "0 = sin esta deteccion (hasta el 24 nov)")
    g.add_argument("--rt-posado-v", type=float, default=0.08,
                   help="|vz| del EKF [m/s] por debajo de la cual el dron se considera quieto")
    g.add_argument("--rt-posado-h", type=float, default=0.12,
                   help="h_rel estimada maxima [m] al quedarse quieto para contar como posado")
    g.add_argument("--rt-desarmar-t", type=float, default=0.5,
                   help="desarme automatico tras el contacto: s con |vz del EKF| < "
                        "--rt-desarmar-v; 0 = no desarma, lo hace el piloto (hasta el 24 nov)")
    g.add_argument("--rt-desarmar-v", type=float, default=0.10,
                   help="|vz| del EKF [m/s] por debajo de la cual el dron esta quieto en el pad")
    return ap


def _quitar_sync_modo(argv):
    """-> (argv sin '--sync-modo tiempo_real', True si estaba)."""
    out, tr, i = [], False, 0
    while i < len(argv):
        x = argv[i]
        if x == "--sync-modo" and i + 1 < len(argv) and argv[i + 1] == MODO:
            tr, i = True, i + 2
            continue
        if x == f"--sync-modo={MODO}":
            tr, i = True, i + 1
            continue
        out.append(x)
        i += 1
    return out, tr


def argumentos(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if "-h" in argv or "--help" in argv:
        parser_rt().print_help()
        print()
        return _ARGUMENTOS(["--help"])
    propios, resto = parser_rt().parse_known_args(argv)
    resto, tr = _quitar_sync_modo(resto)
    tr = tr or propios.tiempo_real
    a = _ARGUMENTOS(resto)
    for k, v in vars(propios).items():
        setattr(a, k, v)
    if tr:
        a.sync = True
        a.sync_modo = MODO
    return a


def instalar(modulo=None):
    """Reemplaza argumentos, Aterrizaje y los campos de resumen.csv del modulo de control
    (aterrizaje_pd_ff). Idempotente."""
    m = modulo or apf
    m.argumentos = argumentos
    m.Aterrizaje = AterrizajeTR
    for c in CAMPOS_RT:
        if c not in m.CAMPOS_RESUMEN:
            m.CAMPOS_RESUMEN.insert(m.CAMPOS_RESUMEN.index("log"), c)
    return m


def main():
    instalar()
    apf.main()


if __name__ == "__main__":
    main()
