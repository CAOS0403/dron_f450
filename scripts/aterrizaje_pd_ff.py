#!/usr/bin/env python3
"""
Aterrizaje autonomo sobre la plataforma oscilatoria: vision + PD + feedforward.

Cadena (la misma del simulador en Python, sim_aterrizaje/landing_sim.py):

  camara /downcam/image --> pad ArUco anidado (ID 1 de lejos, ID 2 de cerca)
     --> punto de aterrizaje en la camara --> FRD --> NED con la actitud del
         dron EN EL INSTANTE DE LA FOTO (historial de ATTITUDE)
     --> filtro de Kalman de la plataforma:
            Z: --estimador armonico (frecuencia conocida, --freq)  [p, v, c]
               --estimador ca: aceleracion constante, SIN frecuencia [p, v, a]
            X-Y: velocidad constante
         con compensacion de latencia (la medicion es del pasado)
     --> PD + feedforward:
            a_cmd = Kp (ref - p) + Kd (v_ref - v) + a_ff
            ref   = p_plataforma + [0, 0, h_ref]
            v_ref = v_plataforma + [0, 0, h_dot],   a_ff = a_plataforma
         fases: alinear -> descenso -> compromiso -> contacto (desarmar)
                (abortar y volver a alinear si el error XY crece)
     --> a ArduCopter en GUIDED a 50 Hz con SET_POSITION_TARGET_LOCAL_NED.
         Por defecto (--salida velacc) la misma ley en cascada:
            v_cmd = v_ref + (wn / 2 zeta) (ref - p),   a = a_ff
         y el lazo de velocidad de ArduPilot (400 Hz) aporta el termino Kd.
         --salida accel manda a_cmd directo (como el simulador), pero con el
         limitador de jerk y los retrasos de ArduPilot el lazo queda al borde
         de la inestabilidad (ver README, seccion 3).

TODO el tiempo es el RELOJ DE SIMULACION de Gazebo (/world/<mundo>/clock); en
la maquina virtual Gazebo corre a 30-60 % del tiempo real.

Uso (con Gazebo, la oscilacion y SITL corriendo; dron en GUIDED, armado y
sobre la plataforma):
  /usr/bin/python3 aterrizaje_pd_ff.py --freq 0.3
  /usr/bin/python3 aterrizaje_pd_ff.py --estimador ca --sync     # sin conocer la frecuencia
Opciones utiles:
  --solo-observar     no manda comandos: solo vision + estimador (prueba)
  --sin-ff            PD sin feedforward (para comparar)
  --estimador ca      estimador sin frecuencia (aceleracion constante)
  --sync              sincronizar el compromiso con la oscilacion sin usar la
                      frecuencia: por defecto mientras la plataforma sube tras
                      un valle (--sync-modo subida); --sync-modo cresta: justo
                      despues de una cresta
  --etiqueta TEXTO    condicion de la prueba, se guarda en logs/resumen.csv
  --lado-grande/--lado-chico   medidas reales del pad [m]
Ctrl+C: deja al dron manteniendo posicion en GUIDED.
"""
import argparse
import collections
import csv
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_pad import DIST as DIST_IDEAL, K as K_IDEAL, R_FRD_CV, CamaraReal, DetectorPad  # noqa: E402

# --- geometria del Iris (models/iris_downcam) ---
CAM_BAJO_BASE = 0.145   # camara 14.5 cm debajo de base_link: lente a 5 cm del pad al tocar,
                        # como en el F450 (antes 0.06) [m]
ALT_PATAS = 0.195       # base_link sobre la punta de las patas [m]
# --- geometria del F450 (models/f450_downcam, --modelo f450) ---
ALT_PATAS_F450 = 0.157
CAM_BAJO_BASE_F450 = 0.10
ROBOT = {"iris": "iris_downcam", "f450": "f450_downcam"}

GUIDED = 4              # custom_mode de ArduCopter
GUIDED_NOGPS = 20
MODOS = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": GUIDED, "LOITER": 5, "LAND": 9,
         "POSHOLD": 16, "GUIDED_NOGPS": GUIDED_NOGPS}
NOMBRE_MODO = {v: k for k, v in MODOS.items()}
G = 9.81


# ==========================================================================
# Estimador (igual que landing_sim.py, con la matriz de transicion analitica)
# ==========================================================================
class AxisKF:
    """KF de 3 estados para un eje de la plataforma.
      'harmonic'  (p, v, c): p'' = -w^2 (p - c), c = altura media (frecuencia conocida)
      'ca'        (p, v, a): aceleracion constante, el jerk es ruido blanco.
                  No supone periodicidad ni frecuencia: sigue cualquier movimiento suave.
      'cv'        (p, v, -): velocidad constante
      'rel'       (r, r', a_p): posicion RELATIVA del pad respecto al dron (X-Y sin
                  posicion del dron, salida actitud). r'' = a_p - a_d, con a_d la
                  aceleracion horizontal del dron calculada de su actitud (entrada
                  conocida, u) y a_p la aceleracion de la plataforma MAS las
                  perturbaciones (arrastre, viento, sesgo de nivel del IMU) como
                  jerk blanco. Al llevar a_d como entrada, el filtro sabe de inmediato
                  que el dron acelero, sin esperar a que lo muestre la camara.
    La medicion llega con latencia L: p(t-L) = [F(-L) x(t)]_0 (en 'rel', menos el
    efecto de la entrada en ese intervalo, L^2/2 u)."""

    def __init__(self, model, q, w=0.0, q_c=1e-4):
        if model == 'harmonic' and w < 1e-6:
            model = 'cv'
        self.model, self.q, self.w, self.q_c = model, q, w, q_c
        self.x = np.zeros(3)
        self.P = np.eye(3)

    def F(self, dt):
        if self.model == 'harmonic':
            w = self.w
            c, s = math.cos(w * dt), math.sin(w * dt)
            return np.array([[c, s / w, 1.0 - c],
                             [-w * s, c, w * s],
                             [0.0, 0.0, 1.0]])
        if self.model in ('ca', 'rel'):
            return np.array([[1.0, dt, 0.5 * dt * dt], [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
        return np.array([[1.0, dt, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])

    def Q(self, dt):
        if self.model in ('ca', 'rel'):      # jerk blanco con densidad q [m^2/s^5]
            return self.q * np.array([[dt**5 / 20, dt**4 / 8, dt**3 / 6],
                                      [dt**4 / 8, dt**3 / 3, dt**2 / 2],
                                      [dt**3 / 6, dt**2 / 2, dt]])
        Q = self.q * np.array([[dt**3 / 3, dt**2 / 2, 0], [dt**2 / 2, dt, 0], [0, 0, 0]])
        if self.model == 'harmonic':
            Q[2, 2] = self.q_c * dt
        return Q

    def init_state(self, z, r):
        self.x = np.array([z, 0.0, z if self.model == 'harmonic' else 0.0])
        p_tercero = {'harmonic': 0.05, 'ca': 1.0, 'rel': 0.5}.get(self.model, 1e-9)
        self.P = np.diag([r, 0.3, p_tercero])

    def acc_de(self, x):
        """Aceleracion del eje para el estado x."""
        if self.model == 'harmonic':
            return -self.w * self.w * (x[0] - x[2])
        if self.model in ('ca', 'rel'):
            return x[2]
        return 0.0

    def predict(self, dt, u=0.0):
        """u: aceleracion del dron en este eje (solo 'rel')."""
        F = self.F(dt)
        self.x = F @ self.x
        if self.model == 'rel' and u:
            self.x = self.x - u * np.array([0.5 * dt * dt, dt, 0.0])
        self.P = F @ self.P @ F.T + self.Q(dt)

    def update(self, z, r, lag, u_lag=0.0):
        """u_lag: aceleracion media del dron durante la latencia (solo 'rel')."""
        H = self.F(-lag)[0] if lag > 0 else np.array([1.0, 0.0, 0.0])
        zp = H @ self.x
        if self.model == 'rel' and lag > 0:
            zp -= 0.5 * lag * lag * u_lag
        S = H @ self.P @ H + r
        K = self.P @ H / S
        self.x = self.x + K * (z - zp)
        self.P = (np.eye(3) - np.outer(K, H)) @ self.P

    @property
    def acc(self):
        return self.acc_de(self.x)


class PlatformKF:
    """Z: 'armonico' (frecuencia conocida w) o 'ca' (aceleracion constante, sin frecuencia).
    X-Y (8 nov 2026, plataforma que se traslada):
      'cv'  velocidad constante (hasta el 8 nov; plataforma quieta en X-Y)
      'ca'  aceleracion constante, posicion ABSOLUTA de la plataforma (salidas con
            posicion del dron: velacc, accel, pva)
      'rel' posicion RELATIVA pad - dron con la aceleracion del dron (de su actitud) como
            entrada (salida actitud, dron real sin GPS). Necesita 'entrada': funcion
            t_sim -> [a_N, a_E] del dron.
    Mediciones parciales (10 nov): R[i] >= SIN_EJE = ese eje no se mide (X-Y de inmediato y
    Z cuando llega la telemetria de su instante); cada eje se inicializa con su 1.a medicion."""

    def __init__(self, w, q_z, q_xy, modelo_z='armonico', modelo_xy='cv', entrada=None):
        eje_z = AxisKF('ca', q_z) if modelo_z == 'ca' else AxisKF('harmonic', q_z, w)
        self.modelo_xy = modelo_xy
        self.ax = [AxisKF(modelo_xy, q_xy), AxisKF(modelo_xy, q_xy), eje_z]
        self.entrada = entrada if modelo_xy == 'rel' else None
        self.ini = [False, False, False]       # cada eje se inicializa con su 1.a medicion
        self.t = 0.0
        self.u = np.zeros(2)          # ultima aceleracion del dron usada [N, E]

    init = property(lambda s: all(s.ini))

    def _u(self, t):
        if self.entrada is None:
            return np.zeros(2)
        u = self.entrada(t)
        return np.zeros(2) if u is None else np.asarray(u, float)

    def predict_to(self, t):
        dt = t - self.t
        if dt > 1e-9:
            u = self._u(self.t + 0.5 * dt)
            self.u = u
            for i, (k, ok) in enumerate(zip(self.ax, self.ini)):
                if ok:
                    k.predict(dt, u[i] if i < 2 else 0.0)
        self.t = max(self.t, t)

    def update(self, z, R, lag):
        """R[i] >= SIN_EJE: ese eje no se actualiza (medicion parcial)."""
        u = self._u(self.t - 0.5 * lag) if lag > 0 else np.zeros(2)
        for i, k in enumerate(self.ax):
            if R[i] >= SIN_EJE:
                continue
            if not self.ini[i]:
                k.init_state(z[i], R[i])
                self.ini[i] = True
            else:
                k.update(z[i], R[i], lag, u[i] if i < 2 else 0.0)

    def reiniciar_xy(self, z, R):
        """Reinicia X-Y con una medicion (pad recuperado tras perderlo)."""
        for i in range(2):
            self.ax[i].init_state(z[i], R[i])
            self.ini[i] = True

    def adelantado(self, L):
        """(p, v, a) predichos L segundos adelante, sin modificar el filtro. En 'rel' se
        supone que el dron mantiene su aceleracion actual."""
        if L <= 0:
            return self.p, self.v, self.a
        xs = [k.F(L) @ k.x for k in self.ax]
        if self.modelo_xy == 'rel':
            for i in range(2):
                xs[i] = xs[i] - self.u[i] * np.array([0.5 * L * L, L, 0.0])
        acc = [k.acc_de(x) for k, x in zip(self.ax, xs)]
        return np.array([x[0] for x in xs]), np.array([x[1] for x in xs]), np.array(acc)

    def limitar_v_xy(self, vmax):
        """Acota la velocidad X-Y estimada a vmax (antes de seguirla sin mediciones)."""
        vx, vy = self.ax[0].x[1], self.ax[1].x[1]
        n = math.hypot(vx, vy)
        if n > vmax > 0:
            self.ax[0].x[1] *= vmax / n
            self.ax[1].x[1] *= vmax / n

    def z_armonico(self, w, q, c):
        """--estimador auto (16 nov 2026): el eje Z pasa de 'ca' al modelo armonico con la
        frecuencia medida en linea (EstimadorFase), conservando la posicion y la velocidad
        estimadas; c = altura media medida. Si ya es armonico, solo actualiza w."""
        k = self.ax[2]
        if k.model == 'harmonic':
            k.w = w
            return
        nuevo = AxisKF('harmonic', q, w)
        nuevo.x = np.array([k.x[0], k.x[1], c])
        nuevo.P = np.diag([k.P[0, 0], k.P[1, 1], 0.01])
        self.ax[2] = nuevo

    def frenar_z(self, vmax):
        """Prediccion vertical sin mediciones (16 nov 2026): con 'ca' la aceleracion estimada
        se extrapola sin limite (en el compromiso, sin el pad en la imagen, la altura estimada
        llego a 1500 m y el contacto nunca se reconocio). Aceleracion a 0 y velocidad acotada
        a vmax. El modelo armonico ya es acotado: no se toca."""
        k = self.ax[2]
        if k.model == 'ca':
            k.x[2] = 0.0
            k.x[1] = min(max(k.x[1], -vmax), vmax)

    def acotar_a_xy(self, amax, a_sin_pad=None):
        """Aceleracion X-Y estimada de la plataforma (modelos ca y rel) acotada a amax; con
        a_sin_pad (sin mediciones), se fija en ese valor (el trim aprendido) en vez de
        extrapolar un pico (16 nov: un cambio de ID 2 a ID 1 dio 1.1 m/s^2 en un cuadro y, con
        0.5 s a ciegas en el compromiso, la estimacion se fue 30 cm y el dron toco a 59 cm)."""
        for i, k in enumerate(self.ax[:2]):
            if k.model in ('ca', 'rel'):
                if a_sin_pad is not None:
                    k.x[2] = float(a_sin_pad[i])
                k.x[2] = min(max(k.x[2], -amax), amax)

    def frenar_xy(self):
        """Velocidad (y aceleracion) X-Y estimada = 0. Se usa sin pad: una velocidad
        estimada con ruido, extrapolada, arrastraba al dron (Gazebo 3 nov: 0.35 m/s
        durante 8 s, el dron se fue a 3-6 m). Al recuperar el pad, X-Y se reinicia."""
        for k in self.ax[:2]:
            k.x[1] = 0.0
            if k.model in ('ca', 'rel'):
                k.x[2] = 0.0

    p = property(lambda s: np.array([k.x[0] for k in s.ax]))
    v = property(lambda s: np.array([k.x[1] for k in s.ax]))
    a = property(lambda s: np.array([k.acc for k in s.ax]))
    # altura media (solo el modelo armonico la estima)
    c = property(lambda s: s.ax[2].x[2] if s.ax[2].model == 'harmonic' else math.nan)


class SincroContacto:
    """Decide cuando iniciar el compromiso final SIN conocer la frecuencia.

    Usa la altura estimada de la plataforma mientras el dron espera a h_commit.
    Las subidas y bajadas se reconocen con una histeresis en posicion,
    delta = max(delta_min, frac * pico a pico), para que el ruido no las dispare.

      0. Si en los ultimos `ventana` s la plataforma se movio menos de `quieta`
         (pico a pico), no hay oscilacion que sincronizar: compromiso inmediato.
      modo 'subida' (por defecto): espera una bajada (valle) y despues a que la
         plataforma haya subido `nivel` del pico a pico desde el valle (con
         velocidad > 0). Con nivel 0.25 es ~30 grados antes del cruce de la media
         hacia arriba en una senoide. Asi el compromiso (~0.7 s) empieza mientras la plataforma
         sube; como el dron la sigue con retraso, es cuando la velocidad relativa
         del contacto es menor (README, seccion 7: barrido de fase).
      modo 'cresta': espera una subida y despues una bajada de delta desde el
         maximo: compromiso justo despues de la cresta (la idea original; en el
         barrido de fase resulto la PEOR fase a 0.3-0.5 Hz).
      Si en `t_max` s no se cumple (movimiento irregular), se compromete en cuanto
      la plataforma no este bajando (vz >= -vz_tol)."""

    def __init__(self, modo="subida", ventana=4.0, quieta=0.02, delta_min=0.01, frac=0.10,
                 nivel=0.25, t_max=15.0, vz_tol=0.05):
        self.modo = modo
        self.ventana, self.quieta = ventana, quieta
        self.delta_min, self.frac, self.nivel = delta_min, frac, nivel
        self.t_max, self.vz_tol = t_max, vz_tol
        self.hist = collections.deque()
        self.t0 = None

    def observar(self, t, z):
        """Llamar en cada ciclo (en todas las fases) para tener la ventana llena."""
        self.hist.append((t, z))
        while self.hist and self.hist[0][0] < t - self.ventana:
            self.hist.popleft()

    def pico_a_pico(self):
        if len(self.hist) < 2:
            return 0.0
        zs = [z for _, z in self.hist]
        return max(zs) - min(zs)

    def empezar(self, t, z):
        self.t0 = t
        self.paso1 = False      # subida: ya bajo (hubo un maximo); cresta: ya subio
        self.zmin = z
        self.zmax = z

    def listo(self, t, z, vz):
        """(True, motivo) cuando conviene iniciar el compromiso."""
        cubierta = self.hist and t - self.hist[0][0] >= 0.75 * self.ventana
        p2p = self.pico_a_pico()
        if cubierta and p2p < self.quieta:
            return True, f"plataforma casi quieta ({p2p * 100:.1f} cm pico a pico)"
        delta = max(self.delta_min, self.frac * p2p)
        if self.modo == "subida":
            if not self.paso1:
                self.zmax = max(self.zmax, z)
                if self.zmax - z > delta:
                    self.paso1 = True
                    self.zmin = z
            else:
                self.zmin = min(self.zmin, z)
                ref = max(self.zmax - self.zmin, p2p)
                subida = z - self.zmin
                if subida > max(delta, self.nivel * ref) and vz > 0:
                    return True, f"subiendo ({subida * 100:.1f} cm sobre el valle)"
        else:
            if not self.paso1:
                self.zmin = min(self.zmin, z)
                if z - self.zmin > delta:
                    self.paso1 = True
                    self.zmax = z
            else:
                self.zmax = max(self.zmax, z)
                if self.zmax - z > delta and vz < 0:
                    return True, f"cresta detectada (bajo {(self.zmax - z) * 100:.1f} cm)"
        if t - self.t0 > self.t_max and vz >= -self.vz_tol:
            return True, f"sin sincronia en {self.t_max:.0f} s"
        return False, None


class EstimadorFase:
    """Periodo y fase de la oscilacion vertical de la plataforma, EN LINEA (16 nov 2026).
    El control no conoce la frecuencia: la mide de la altura estimada de la plataforma
    (filtro de Kalman, a partir de la camara y de la altura del dron; nunca de la verdad).

    La altura pasa por un paso bajo (tau 0.2 s). Crestas y valles con histeresis
    delta = max(delta_min, frac * pico a pico); se guarda el instante del extremo (no el de
    la deteccion, que llega delta despues) y se descartan los extremos que difieren del
    anterior menos del 40 % del pico a pico (ruido). Semiperiodo = tiempo entre extremos
    consecutivos; periodo = 2 x mediana de los ultimos n_semi. Fase en grados con la
    convencion de la sincronia: 0 = cruce de la media subiendo, 90 = cresta, 180 = cruce
    bajando, 270 = valle. Listo con >= 4 extremos, semiperiodos consistentes (dispersion
    < 25 %) y pico a pico >= quieta. Sigue observando en todas las fases y entre intentos:
    un aborto no hace esperar otro periodo."""

    def __init__(self, delta_min=0.02, frac=0.20, quieta=0.02, n_semi=3, p_min=1.5, p_max=20.0,
                 tau=0.2):
        self.delta_min, self.frac, self.quieta = delta_min, frac, quieta
        self.n_semi, self.p_min, self.p_max, self.tau = n_semi, p_min, p_max, tau
        self.extremos = collections.deque(maxlen=10)   # (t, 'max'/'min', z)
        self.buscando = None                           # 'max' o 'min'
        self.cand = None                               # (t, z) del extremo candidato
        self.hist = collections.deque()                # (t, z filtrada) para el pico a pico
        self.ventana = 1.5 * p_max
        self.zf = None
        self.t_ant = None

    def observar(self, t, z):
        if self.zf is None:
            self.zf, self.t_ant = z, t
        dt = t - self.t_ant
        if dt <= 0:
            return
        self.t_ant = t
        self.zf += (z - self.zf) * min(1.0, dt / self.tau)
        z = self.zf
        self.hist.append((t, z))
        while self.hist and self.hist[0][0] < t - self.ventana:
            self.hist.popleft()
        delta = max(self.delta_min, self.frac * self.pico_a_pico())
        if self.cand is None:
            self.cand = (t, z)
            return
        if self.buscando is None:                       # primer movimiento claro
            if z - self.cand[1] > delta:
                self.buscando, self.cand = "max", (t, z)
            elif self.cand[1] - z > delta:
                self.buscando, self.cand = "min", (t, z)
            return
        if self.buscando == "max":
            if z >= self.cand[1]:
                self.cand = (t, z)
            elif self.cand[1] - z > delta:
                self._extremo("max")
                self.buscando, self.cand = "min", (t, z)
        else:
            if z <= self.cand[1]:
                self.cand = (t, z)
            elif z - self.cand[1] > delta:
                self._extremo("min")
                self.buscando, self.cand = "max", (t, z)

    def _extremo(self, tipo):
        t, z = self.cand
        if self.extremos:
            t0, tipo0, z0 = self.extremos[-1]
            if t - t0 < 0.5 * self.p_min or abs(z - z0) < 0.4 * self.pico_a_pico():
                # semiperiodo imposible o salto chico: ruido. Si es del mismo tipo que el
                # ultimo extremo y mas marcado, lo reemplaza
                if tipo == tipo0 and ((tipo == "max" and z > z0) or (tipo == "min" and z < z0)):
                    self.extremos[-1] = (t, tipo, z)
                return
            if tipo == tipo0:                           # dos del mismo tipo: quedarse con el mas marcado
                if (tipo == "max" and z > z0) or (tipo == "min" and z < z0):
                    self.extremos[-1] = (t, tipo, z)
                return
        self.extremos.append((t, tipo, z))

    def pico_a_pico(self):
        if len(self.hist) < 2:
            return 0.0
        zs = [z for _, z in self.hist]
        return max(zs) - min(zs)

    def _semis(self):
        ex = list(self.extremos)
        return [b[0] - a[0] for a, b in zip(ex, ex[1:]) if a[1] != b[1]][-self.n_semi:]

    def periodo(self):
        semis = self._semis()
        if not semis:
            return None
        P = 2.0 * float(np.median(semis))
        return P if self.p_min <= P <= self.p_max else None

    def listo(self):
        semis = self._semis()
        if len(self.extremos) < 4 or len(semis) < 2 or self.pico_a_pico() < self.quieta:
            return False
        m = float(np.median(semis))
        return self.periodo() is not None and max(abs(x - m) for x in semis) <= 0.25 * m

    def fase(self, t):
        """Fase [grados] en el instante t, o None si no esta listo."""
        if not self.listo():
            return None
        P = self.periodo()
        t_e, tipo, _ = self.extremos[-1]
        # el paso bajo atrasa la senal atan(w tau) / w: el extremo real fue antes
        w = 2.0 * math.pi / P
        t_e -= math.atan(w * self.tau) / w
        base = 90.0 if tipo == "max" else 270.0
        return (base + 360.0 * (t - t_e) / P) % 360.0

    def proximo(self, t, fase_obj, t_min):
        """Primer instante >= t + t_min en que la fase vale fase_obj, o None."""
        f = self.fase(t)
        if f is None:
            return None
        P = self.periodo()
        dt = ((fase_obj - f) % 360.0) / 360.0 * P
        while dt < t_min:
            dt += P
        return t + dt


def sat_vec(v, m):
    n = float(np.linalg.norm(v))
    return v if n <= m else v * (m / n)


def R_ned_frd(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def quat_euler(roll, pitch, yaw):
    """Cuaternion [w, x, y, z] de los angulos de Euler (ZYX, como ArduPilot)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def R_camara(arriba="adelante"):
    """FRD <- camara OpenCV para una camara que mira hacia abajo, segun hacia donde
    del dron apunta la parte de ARRIBA de la imagen (adelante, atras, derecha, izquierda)."""
    u = {"adelante": (1, 0, 0), "atras": (-1, 0, 0),
         "derecha": (0, 1, 0), "izquierda": (0, -1, 0)}[arriba]
    y = -np.array(u, float)
    d = np.array([0.0, 0.0, 1.0])
    return np.column_stack([np.cross(y, d), y, d])


# ==========================================================================
# Historial con interpolacion (para la actitud/posicion en el instante de la foto)
# ==========================================================================
class Historial:
    def __init__(self, n=400, angulos=False):
        self.d = collections.deque(maxlen=n)
        self.angulos = angulos
        self.lock = threading.Lock()

    def agregar(self, t, x):
        with self.lock:
            if self.d and t <= self.d[-1][0]:
                return
            self.d.append((t, np.asarray(x, float)))

    def ultimo(self):
        with self.lock:
            return self.d[-1] if self.d else (None, None)

    def en(self, t):
        with self.lock:
            if not self.d:
                return None
            if t <= self.d[0][0]:
                return self.d[0][1].copy()
            if t >= self.d[-1][0]:
                return self.d[-1][1].copy()
            lo, hi = 0, len(self.d) - 1
            while hi - lo > 1:
                m = (lo + hi) // 2
                if self.d[m][0] <= t:
                    lo = m
                else:
                    hi = m
            (t0, x0), (t1, x1) = self.d[lo], self.d[hi]
        a = (t - t0) / max(t1 - t0, 1e-9)
        dx = x1 - x0
        if self.angulos:
            dx = (dx + math.pi) % (2 * math.pi) - math.pi
        return x0 + a * dx


class SincroTiempo:
    """offset = t_sim - t_boot del autopiloto (en SITL con lock-step es constante)."""

    def __init__(self):
        self.m = collections.deque(maxlen=200)
        self.off = None

    def muestra(self, t_sim, t_boot):
        if t_sim is None:
            return
        self.m.append(t_sim - t_boot)
        self.off = float(np.median(self.m))

    def a_boot(self, t_sim):
        return None if self.off is None else t_sim - self.off


# ==========================================================================
# Entradas de Gazebo: reloj, imagen, verdad de terreno (solo para metricas)
# ==========================================================================
class EntradasGazebo:
    def __init__(self, mundo, topic_img, robot="iris_downcam", camara=None):
        # camara: CamaraReal (--modelo f450) -> la imagen ideal de Gazebo se convierte en la
        # de la camara real del F450 antes de entregarla a la vision
        self.camara = camara
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.node = Node()
        self.lock = threading.Lock()
        self._t = None
        self._img = (0, None, None)
        self._crudo = (0, None, None)
        self._retraso = None
        self._plat = None
        self._plat_xy = (0.0, 0.0, 0.0, 0.0)   # mov_x, mov_y, sus velocidades (Gazebo: x Este, y Norte)
        self._dron = None
        self._dron_v = None                    # velocidad del dron por diferencias de la pose
        self._dron_ant = None
        self.robot = robot

        def on_clock(c):
            # c.system = hora del sistema cuando Gazebo publico el mensaje (misma maquina):
            # time.time() - system = cuanto tardo en llegar a este proceso. Una cola en
            # gz-transport atrasa por igual reloj, imagenes y pose, asi que no se ve
            # comparando el reloj con la imagen; se ve aqui.
            try:
                sis = c.system.sec + c.system.nsec * 1e-9
            except AttributeError:
                sis = 0.0
            with self.lock:
                self._t = c.sim.sec + c.sim.nsec * 1e-9
                if sis > 1e9:
                    self._retraso = time.time() - sis

        # La callback solo guarda los bytes: la conversion a gris se hace en ultima_imagen(),
        # una vez por cuadro usado. Con la camara a 1280x800 la conversion en la callback
        # (~10-25 ms en la VM) retrasaba el hilo de gz-transport, que tambien entrega el
        # reloj y la pose: se acumulaba una cola de ~0.5 s y la imagen quedaba asociada a la
        # posicion del dron de 0.5 s despues (etapa A, 3 nov: 5 de 5 fallas).
        def on_img(m):
            if m.width == 0:
                return
            t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            crudo = (m.width, m.height, m.step, m.data)
            with self.lock:
                self._crudo = (self._crudo[0] + 1, t, crudo)

        def on_joint(m):
            js = {j.name: j for j in m.joint}
            with self.lock:
                if "lift" in js:
                    j = js["lift"]
                    self._plat = (j.axis1.position, j.axis1.velocity)
                if "mov_x" in js and "mov_y" in js:      # modelo con mesa X-Y (8 nov 2026)
                    jx, jy = js["mov_x"], js["mov_y"]
                    self._plat_xy = (jx.axis1.position, jy.axis1.position,
                                     jx.axis1.velocity, jy.axis1.velocity)

        def on_pose(m):
            ts = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            for p in m.pose:
                if p.name == self.robot:
                    r = np.array([p.position.x, p.position.y, p.position.z])
                    with self.lock:
                        self._dron = r
                        # velocidad: diferencia con la muestra de hace >= 40 ms simulados
                        if self._dron_ant is None or ts < self._dron_ant[0]:
                            self._dron_ant = (ts, r)
                        elif ts - self._dron_ant[0] >= 0.04:
                            self._dron_v = (r - self._dron_ant[1]) / (ts - self._dron_ant[0])
                            self._dron_ant = (ts, r)
                    return

        ok = self.node.subscribe(Clock, f"/world/{mundo}/clock", on_clock)
        ok &= self.node.subscribe(Image, topic_img, on_img)
        if not ok:
            raise SystemExit("No se pudo suscribir al reloj o a la camara de Gazebo")
        self.node.subscribe(Model, "/plataforma/joint_state", on_joint)
        self.node.subscribe(Pose_V, f"/world/{mundo}/dynamic_pose/info", on_pose)

    def t_sim(self):
        with self.lock:
            return self._t

    def retraso(self):
        """Atraso de entrega de los mensajes de Gazebo [s de reloj de pared], o None."""
        with self.lock:
            return self._retraso

    def ultima_imagen(self):
        with self.lock:
            n, t, crudo = self._crudo
            if n == self._img[0] or crudo is None:
                return self._img
        w, h, paso, datos = crudo
        buf = np.frombuffer(datos, np.uint8)
        if len(buf) == h * (paso or w) and (paso or w) == w:          # L8 (gris)
            gris = buf.reshape(h, w)
        else:                                                        # R8G8B8
            paso = paso or w * 3
            rgb = buf.reshape(h, paso)[:, :w * 3].reshape(h, w, 3)
            gris = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        if self.camara is not None:
            gris = self.camara.aplicar(gris)
        with self.lock:
            self._img = (n, t, gris)
            return self._img

    def verdad(self):
        """{'plat_z': desplazamiento de la junta [m], 'plat_vz', 'plat_x', 'plat_y',
        'plat_vx', 'plat_vy' (mesa X-Y, marco de Gazebo), 'dron': xyz mundo,
        'dron_v': velocidad xyz mundo} o None. SOLO para metricas: el control no la usa."""
        with self.lock:
            if self._plat is None:
                return None
            px, py, pvx, pvy = self._plat_xy
            return {"plat_z": self._plat[0], "plat_vz": self._plat[1],
                    "plat_x": px, "plat_y": py, "plat_vx": pvx, "plat_vy": pvy,
                    "dron": None if self._dron is None else self._dron.copy(),
                    "dron_v": None if self._dron_v is None else self._dron_v.copy()}


# ==========================================================================
# Vehiculo (MAVLink)
# ==========================================================================
class RuidoAltura:
    """Ruido de la altura del F450 sin GPS, agregado a la telemetria de SITL (solo
    simulacion, --ruido-f450). Medido por Carlos (3 nov 2026, 60 s quieto):
    relative_alt sd 12 cm y 65 cm pico a pico; vz sd 1.2 cm/s, entera en cm/s.
    Modelo: deriva Ornstein-Uhlenbeck en la altura (sd 0.12 m, constante 3 s) y ruido
    blanco + sesgo en la vz; la deriva no pasa a la vz (en el F450 la vz casi no la
    refleja). Hace falta porque los SIM_BARO_* de SITL no se ven en relative_alt en
    este montaje (medir_altura.py, 4 nov: 0.0 cm con SIM_BARO_RND 0.1)."""

    def __init__(self, sigma=0.12, tau=3.0, sigma_vz=0.012, sesgo_vz=0.003, semilla=None):
        self.rng = np.random.default_rng(semilla)
        self.sigma, self.tau, self.sigma_vz = sigma, tau, sigma_vz
        self.sesgo = self.rng.normal(0.0, sesgo_vz)
        self.deriva = self.rng.normal(0.0, sigma)
        self.t = None

    def deriva_en(self, tb):
        if self.t is not None and tb > self.t:
            dt = min(tb - self.t, 1.0)
            a = math.exp(-dt / self.tau)
            self.deriva = a * self.deriva + self.sigma * math.sqrt(1 - a * a) * self.rng.normal()
        if self.t is None or tb > self.t:
            self.t = tb
        return self.deriva

    def vz(self, vz, cuantizar=False):
        v = vz + self.sesgo + self.rng.normal(0.0, self.sigma_vz)
        return round(v * 100.0) / 100.0 if cuantizar else v


SIN_EJE = 1e5          # varianza que marca "este eje no se mide" en PlatformKF.update


class RetrasoMAVLink:
    """Retraso de entrega de la telemetria del F450 por UART + MAVProxy (solo simulacion,
    --retraso-f450). Medido por Carlos (9 nov 2026, 60 s): mediana 2-5 ms, p95 160-180 ms,
    maximo ~300 ms; MAVProxy reenvia en rafagas. Modelo: retencion de 0.10-0.30 s que
    empieza al azar 1.2 veces por segundo; los mensajes retenidos salen juntos al final.
    Da mediana 4 ms, p95 ~167 ms y maximo 300 ms. Es conservador: retiene mas seguido
    de lo que se vieron huecos largos (cada ~15 s)."""

    def __init__(self, tasa=1.2, d_min=0.10, d_max=0.30, base=0.003, semilla=None):
        self.rng = np.random.default_rng(semilla)
        self.tasa, self.d_min, self.d_max, self.base = tasa, d_min, d_max, base
        self.fin = -1e9
        self.t_ant = None

    def liberar(self, t):
        """Hora (en el reloj de t) a la que se entrega un mensaje recibido en t."""
        dt = 0.02 if self.t_ant is None else min(max(t - self.t_ant, 0.0), 0.1)
        self.t_ant = t
        if t < self.fin:
            return self.fin
        if self.rng.random() < self.tasa * dt:
            self.fin = t + self.rng.uniform(self.d_min, self.d_max)
            return self.fin
        return t + self.base + abs(self.rng.normal(0.0, 0.001))


class PerdidaDeteccion:
    """Solo simulacion (--perdida-det): descarta detecciones del pad en rafagas, con un
    modelo de dos estados (bueno / perdido; Gilbert-Elliott). frac = fraccion de cuadros
    perdidos, rafaga = largo medio de una perdida en cuadros.
    F450 (vuelos del 10-11 nov, 190 s con el pad en la imagen): 95 % de cuadros detectados,
    huecos de 1-2 cuadros casi siempre (-> frac 0.05, rafaga 2.2). La cifra de 40-55 % del
    reporte incluye los tramos con el pad fuera de la imagen; eso ya lo modela la camara."""

    def __init__(self, frac, rafaga=2.2, semilla=None):
        self.rng = np.random.default_rng(semilla)
        self.p_bg = 1.0 / max(rafaga, 1.0)
        frac = min(max(frac, 0.0), 0.95)
        self.p_gb = frac * self.p_bg / (1.0 - frac)
        self.perdido = False

    def descartar(self):
        if self.perdido:
            self.perdido = self.rng.random() >= self.p_bg
        else:
            self.perdido = self.rng.random() < self.p_gb
        return self.perdido


class PerturbacionActitud:
    """Solo simulacion (--perturbacion-f450, salida actitud): suma a la actitud que se manda
    al autopiloto la inclinacion equivalente a la perturbacion horizontal medida en el F450
    (hover de 72 s del 12 nov): un sesgo fijo de 0.064 m/s^2 por eje (0.37 grados de trim) y
    una perturbacion aleatoria de 0.10 m/s^2 (0.58 grados; proceso de Ornstein-Uhlenbeck con
    1 s de correlacion). En el dron real la actitud medida se aparta asi del objetivo; aqui el
    dron de la simulacion se inclina de verdad esos angulos, asi que la camara y la actitud
    medida lo ven igual que en el real. El script no conoce esta perturbacion: su registro
    (roll_c, pitch_c) guarda lo que el pidio."""

    def __init__(self, reloj, sesgo=0.064, sd=0.10, tau=1.0, semilla=None):
        self.reloj, self.sesgo, self.sd, self.tau = reloj, sesgo, sd, tau
        self.rng = np.random.default_rng(semilla)
        self.ou = np.zeros(2)
        self.t = None

    def aplicar(self, roll, pitch):
        t = self.reloj()
        if t is not None:
            dt = 0.0 if self.t is None else min(max(t - self.t, 0.0), 0.2)
            self.t = t
            a = math.exp(-dt / self.tau)
            self.ou = a * self.ou + self.sd * math.sqrt(1.0 - a * a) * self.rng.standard_normal(2)
        # aceleracion extra [adelante, derecha] -> pitch = -a_ad / g, roll = +a_de / g
        ex = (self.ou - self.sesgo) / G
        return roll + ex[1], pitch - ex[0]


class MonitorAltura:
    """Revisa que la altura del EKF sea creible (F450, 10 nov, sesion 040: con el Pixhawk
    montado rigido, vibracion Z 25-38 m/s^2 y cientos de clipping; la vz del EKF marco
    -2 a -12 m/s mientras el dron subia, y en GUIDED_NOGPS el dron subio de 1.1 a 2.7 m en
    1.4 s aunque se le pedia bajar). Con la vz mal, la altura del script (integral de vz)
    y el lazo de altura del Pixhawk estan mal a la vez: el script no lo puede corregir,
    solo detectarlo y avisar (el piloto pasa a STABILIZE; ALT_HOLD tambien usa el EKF).

    Pruebas (umbrales elegidos con los vuelos del 10-11 nov):
      dif   |subida del EKF - subida del barometro| (ambas en 1 s) > --mon-dif durante 0.5 s.
            Montaje sobre espuma (sesiones 042-045, 10 min en el aire): maximo 1.5 m/s.
            Montaje rigido: mediana 4.2 m/s, hasta 13 m/s.
      clip  clipping del acelerometro: >= --mon-clip en 5 s (espuma: maximo 9; rigido: 131).
      var   pos_vert_variance del EKF > --mon-var (espuma <= 0.07; rigido hasta 5).
      vib   vibracion Z media en 1 s > --mon-vib: solo aviso en vuelo; antes de tomar el
            control, no lo toma (espuma: maximo 29; rigido: hasta 36).
    Si no llegan VIBRATION / SCALED_PRESSURE / EKF_STATUS_REPORT, esa prueba no se hace."""

    def __init__(self, veh, dif=2.0, t_dif=0.5, clip=20, var=0.5, vib=30.0):
        self.veh = veh
        self.u_dif, self.t_dif, self.u_clip, self.u_var, self.u_vib = dif, t_dif, clip, var, vib
        self.dif_desde = None
        self.dif = math.nan
        self.vib_z = math.nan

    @staticmethod
    def _pendiente(t, y):
        t = np.asarray(t, float)
        y = np.asarray(y, float)
        tc = t - t.mean()
        d = float(tc @ tc)
        return float(tc @ (y - y.mean()) / d) if d > 0 else math.nan

    def disponibles(self):
        v = self.veh
        return {"barometro": bool(getattr(v, "baro", None) and len(v.baro)),
                "vibracion": bool(getattr(v, "vib", None) and len(v.vib)),
                "ekf": bool(getattr(v, "ekf_var", None) and len(v.ekf_var))}

    def revisar(self, tb, previo=False):
        """-> (fallas, avisos): listas de textos. tb = tiempo del autopiloto [s]."""
        fallas, avisos = [], []
        v = self.veh
        if tb is None:
            return fallas, avisos
        # subida del EKF (vz de la fuente elegida) contra la del barometro, en 1 s
        baro = [m for m in list(getattr(v, "baro", ())) if tb - 1.0 <= m[0] <= tb]
        vz = [x for t_, x in list(v.pos.d) if tb - 1.0 <= t_ <= tb] if hasattr(v.pos, "d") else []
        self.dif = math.nan
        if len(baro) >= 8 and len(vz) >= 10:
            sube_baro = self._pendiente([m[0] for m in baro], [m[1] for m in baro])
            sube_ekf = -float(np.mean([x[5] for x in vz]))
            self.dif = sube_ekf - sube_baro
            if abs(self.dif) > self.u_dif:
                self.dif_desde = tb if self.dif_desde is None else self.dif_desde
                if tb - self.dif_desde >= self.t_dif:
                    fallas.append(f"subida del EKF {sube_ekf:+.1f} m/s y del barometro "
                                  f"{sube_baro:+.1f} m/s")
            else:
                self.dif_desde = None
        vib = [m for m in list(getattr(v, "vib", ())) if tb - 5.0 <= m[0] <= tb + 0.5]
        if vib:
            v1 = [m[1] for m in vib if m[0] >= tb - 1.0]
            self.vib_z = float(np.mean(v1)) if v1 else math.nan
            if len(vib) >= 2 and vib[-1][2] - vib[0][2] >= self.u_clip:
                fallas.append(f"clipping del acelerometro +{vib[-1][2] - vib[0][2]:.0f} en 5 s")
            if self.vib_z > self.u_vib:
                (fallas if previo else avisos).append(f"vibracion Z {self.vib_z:.0f} m/s^2")
        ekf = list(getattr(v, "ekf_var", ()))
        if ekf and tb - ekf[-1][0] < 2.0 and ekf[-1][1] > self.u_var:
            fallas.append(f"varianza vertical del EKF {ekf[-1][1]:.2f}")
        return fallas, avisos


class Vehiculo:
    """Enlace MAVLink con ArduCopter (SITL o el Pixhawk real).

    Altura y velocidad vertical del dron, segun lo que publique el autopiloto:
      local  -> LOCAL_POSITION_NED (SITL, o real con fuente de posicion externa)
      vz     -> integral de GLOBAL_POSITION_INT.vz (velocidad vertical del EKF).
                Sin GPS es la mejor opcion: relative_alt sale del barometro y en el
                F450 se mueve 0.65 m p-p en 60 s quieto; la vz tiene sd 0.012 m/s.
                La deriva lenta de la integral la absorbe el estimador de la
                plataforma (el control vertical es relativo al pad).
      global -> GLOBAL_POSITION_INT (relative_alt, vz)
      vfr    -> VFR_HUD (alt, climb; sin time_boot_ms, se fecha a la llegada)
    Con 'auto' se elige al arrancar la primera disponible en ese orden y ya no
    cambia en vuelo (un cambio de fuente seria un salto de altura). Sin fuente
    'local' solo se usa la vertical: el control X-Y es relativo al pad.

    Las tasas se piden con SET_MESSAGE_INTERVAL y se vuelven a pedir cada 2 s:
    un REQUEST_DATA_STREAM de MAVProxy o de la estacion de tierra puede regresarlas
    a la tasa del stream (4 Hz en el F450). tasa() mide lo que llega de verdad."""
    FUENTES = ("local", "vz", "global", "vfr")
    # id -> intervalo [us]: ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, VFR_HUD a 50 Hz;
    # SCALED_PRESSURE 20 Hz, VIBRATION 10 Hz, EKF_STATUS_REPORT 5 Hz (para MonitorAltura)
    MENSAJES = {30: 20000, 32: 20000, 33: 20000, 74: 20000, 29: 50000, 241: 100000, 193: 200000}

    def __init__(self, url, reloj, baud=921600, fuente_z="auto", ruido=None, retraso=None):
        from pymavlink import mavutil
        self.mavutil = mavutil
        print(f"Conectando a {url} ...")
        self.m = mavutil.mavlink_connection(url, baud=baud, source_system=255,
                                            source_component=191, autoreconnect=True)
        hb = self.m.wait_heartbeat(timeout=30)
        if hb is None:
            raise SystemExit(f"Sin HEARTBEAT en {url}. Esta corriendo SITL / conectado el Pixhawk?")
        self.sys, self.comp = self.m.target_system, self.m.target_component or 1
        print(f"Autopiloto: sistema {self.sys}, componente {self.comp}")
        self.reloj = reloj
        self.ruido = ruido                 # RuidoAltura o None (solo simulacion)
        self.retraso = retraso             # RetrasoMAVLink o None (solo simulacion)
        self.pend_rx = collections.deque()
        self.sync = SincroTiempo()
        self.hist = {f: Historial() for f in self.FUENTES}   # t_boot -> [N, E, D, vN, vE, vD]
        self.fuente = None if fuente_z == "auto" else fuente_z
        self.pos = self.hist[self.fuente or "local"]
        self.att = Historial(angulos=True)  # t_boot -> [roll, pitch, yaw]
        self.perturbacion = None                      # PerturbacionActitud (solo simulacion)
        self.baro = collections.deque(maxlen=200)     # (t_boot, altura del barometro [m])
        self.p_ref = None
        self.vib = collections.deque(maxlen=120)      # (t_boot, vibracion Z, clipping total)
        self.ekf_var = collections.deque(maxlen=50)   # (t_boot, pos_vert_variance, flags)
        self.ult_llegada = {}
        self.llegadas = {f: collections.deque(maxlen=200) for f in self.FUENTES + ("att",)}
        self.ult_pared = {}                # hora de pared de la ultima llegada, por fuente
        self.vz_ant = None                 # (t_boot, vD) de la muestra anterior, para integrar
        self.z_int = 0.0
        self.t_pedir = 0.0
        self.params = {}
        self.armado = False
        self.modo = None
        self.lock_tx = threading.Lock()
        self.vivo = True
        self.hilo = threading.Thread(target=self._rx, daemon=True)
        self.hilo.start()
        self.pedir_tasas()

    def pedir_tasas(self):
        """ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT y VFR_HUD a 50 Hz, y los
        mensajes del monitor de altura (MENSAJES)."""
        for msg_id, us in self.MENSAJES.items():
            self.comando(self.mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, us)
        self.t_pedir = time.time()

    def tasa(self, fuente=None, ventana=2.0):
        """Mensajes por segundo de una fuente (por defecto la elegida), medidos con el
        reloj del autopiloto (time_boot_ms). En SITL es tiempo simulado: con un RTF de
        0.3, 50 Hz simulados llegan a ~15 Hz de reloj de pared y siguen siendo 50 Hz."""
        q = list(self.llegadas.get(fuente or self.fuente or "local") or [])
        if len(q) < 2:
            return 0.0
        # dejaron de llegar: se mira con el reloj de pared, no con la sincronia de relojes
        if time.time() - self.ult_pared.get(fuente or self.fuente or "local", 0.0) > 1.0:
            return 0.0
        sel = [t for t in q if q[-1] - t <= ventana]
        if len(sel) < 2 or sel[-1] <= sel[0]:
            return 0.0
        return (len(sel) - 1) / (sel[-1] - sel[0])

    def _integrar_vz(self, tb, msg, vD, zD):
        if self.vz_ant is None:
            self.z_int = zD                              # arranca en la altura del barometro
        else:
            dt = tb - self.vz_ant[0]
            if 0.0 < dt < 1.0:
                self.z_int += 0.5 * (vD + self.vz_ant[1]) * dt
        self.vz_ant = (tb, vD)
        self.hist["vz"].agregar(tb, [0.0, 0.0, self.z_int, 0.0, 0.0, vD])

    def _rx(self):
        mav = self.mavutil.mavlink
        while self.vivo:
            if time.time() - self.t_pedir > 2.0:
                self.pedir_tasas()
            try:
                msg = self.m.recv_match(blocking=True,
                                        timeout=0.005 if self.pend_rx else 0.2)
            except Exception as e:      # conexion caida: autoreconnect lo intenta
                print("MAVLink:", e)
                time.sleep(0.2)
                continue
            if msg is not None:
                t_r = self.reloj() if self.retraso is not None else None
                if t_r is not None:
                    self.pend_rx.append((self.retraso.liberar(t_r), msg))
                else:
                    self._procesar(msg)
            if self.pend_rx:
                t_r = self.reloj()
                while self.pend_rx and t_r is not None and self.pend_rx[0][0] <= t_r:
                    self._procesar(self.pend_rx.popleft()[1])

    def _procesar(self, msg):
        mav = self.mavutil.mavlink
        tipo = msg.get_type()
        if msg.get_srcSystem() != self.sys:
            return
        ahora = self.reloj()
        if tipo == "LOCAL_POSITION_NED":
            tb = msg.time_boot_ms * 1e-3
            self.sync.muestra(ahora, tb)
            z, vz = msg.z, msg.vz
            if self.ruido is not None:
                z = z - self.ruido.deriva_en(tb)
                vz = self.ruido.vz(vz)
            self.hist["local"].agregar(tb, [msg.x, msg.y, z, msg.vx, msg.vy, vz])
            self.ult_llegada["local"] = ahora
            self.llegadas["local"].append(tb)
            self.ult_pared["local"] = time.time()
        elif tipo == "GLOBAL_POSITION_INT":
            tb = msg.time_boot_ms * 1e-3
            self.sync.muestra(ahora, tb)
            zD, vD = -msg.relative_alt * 1e-3, msg.vz * 1e-2
            if self.ruido is not None:
                zD = round((zD - self.ruido.deriva_en(tb)) * 1000.0) / 1000.0
                vD = self.ruido.vz(vD, cuantizar=True)
            self.hist["global"].agregar(tb, [0.0, 0.0, zD, 0.0, 0.0, vD])
            self._integrar_vz(tb, msg, vD, zD)
            for f in ("global", "vz"):
                self.ult_llegada[f] = ahora
                self.llegadas[f].append(tb)
                self.ult_pared[f] = time.time()
        elif tipo == "VFR_HUD":
            tb = self.sync.a_boot(ahora)
            if tb is not None:
                self.hist["vfr"].agregar(tb, [0.0, 0.0, -msg.alt, 0.0, 0.0, -msg.climb])
                self.ult_llegada["vfr"] = ahora
                self.llegadas["vfr"].append(tb)
                self.ult_pared["vfr"] = time.time()
        elif tipo == "ATTITUDE":
            tb = msg.time_boot_ms * 1e-3
            self.sync.muestra(ahora, tb)
            self.att.agregar(tb, [msg.roll, msg.pitch, msg.yaw])
            self.llegadas["att"].append(tb)
            self.ult_pared["att"] = time.time()
        elif tipo == "SCALED_PRESSURE":
            tb = msg.time_boot_ms * 1e-3
            if msg.press_abs > 0:
                self.p_ref = self.p_ref or msg.press_abs
                self.baro.append((tb, 44330.0 * (1.0 - (msg.press_abs / self.p_ref) ** 0.190295)))
        elif tipo == "VIBRATION":
            tb = msg.time_usec * 1e-6
            self.vib.append((tb, msg.vibration_z, msg.clipping_0 + msg.clipping_1 + msg.clipping_2))
        elif tipo == "EKF_STATUS_REPORT":
            tb = self.sync.a_boot(ahora)
            if tb is not None:
                self.ekf_var.append((tb, msg.pos_vert_variance, msg.flags))
        elif tipo == "HEARTBEAT" and msg.type != mav.MAV_TYPE_GCS:
            self.armado = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            self.modo = msg.custom_mode
        elif tipo == "PARAM_VALUE":
            self.params[msg.param_id] = msg.param_value
        elif tipo == "STATUSTEXT":
            print(f"  [ArduPilot] {msg.text}")

    def elegir_fuente(self, espera=2.0):
        """Fija la fuente de altura (una sola vez, antes de volar)."""
        if self.fuente is None:
            t0 = time.time()
            while time.time() - t0 < espera:
                time.sleep(0.05)
            for f in self.FUENTES:
                if f in self.ult_llegada:
                    self.fuente = f
                    break
        if self.fuente is not None:
            self.pos = self.hist[self.fuente]
        return self.fuente

    def leer_param(self, nombre, timeout=2.0):
        """Valor de un parametro del autopiloto, o None si no existe / no responde."""
        self.params.pop(nombre, None)
        with self.lock_tx:
            self.m.mav.param_request_read_send(self.sys, self.comp, nombre.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if nombre in self.params:
                return float(self.params[nombre])
            time.sleep(0.02)
        return None

    def comando(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        with self.lock_tx:
            self.m.mav.command_long_send(self.sys, self.comp, cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def t_boot_ms(self):
        tb = self.sync.a_boot(self.reloj() or 0.0)
        return int(max(tb or 0.0, 0.0) * 1000) & 0xFFFFFFFF

    def enviar_accel(self, a_ned, yaw):
        mav = self.mavutil.mavlink
        mask = (mav.POSITION_TARGET_TYPEMASK_X_IGNORE | mav.POSITION_TARGET_TYPEMASK_Y_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_Z_IGNORE | mav.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_VY_IGNORE | mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        with self.lock_tx:
            self.m.mav.set_position_target_local_ned_send(
                self.t_boot_ms(), self.sys, self.comp, mav.MAV_FRAME_LOCAL_NED, mask,
                0, 0, 0, 0, 0, 0, float(a_ned[0]), float(a_ned[1]), float(a_ned[2]), yaw, 0)

    def enviar_velacc(self, v_ned, a_ned, yaw):
        """Velocidad + aceleracion (feedforward): ArduCopter GUIDED velaccel_control_run."""
        mav = self.mavutil.mavlink
        mask = (mav.POSITION_TARGET_TYPEMASK_X_IGNORE | mav.POSITION_TARGET_TYPEMASK_Y_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_Z_IGNORE | mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        with self.lock_tx:
            self.m.mav.set_position_target_local_ned_send(
                self.t_boot_ms(), self.sys, self.comp, mav.MAV_FRAME_LOCAL_NED, mask,
                0, 0, 0, *[float(x) for x in v_ned], *[float(x) for x in a_ned], yaw, 0)

    def enviar_actitud(self, roll, pitch, yaw, thrust):
        """SET_ATTITUDE_TARGET (GUIDED o GUIDED_NOGPS): angulo + empuje. Con GUID_OPTIONS = 0
        el empuje es tasa de ascenso: 0.5 mantiene altura, 0 baja a WP_SPD_DN, 1 sube a
        WP_SPD_UP. Mascara 7: se ignoran las velocidades angulares."""
        if self.perturbacion is not None:
            roll, pitch = self.perturbacion.aplicar(roll, pitch)
        q = quat_euler(roll, pitch, yaw)
        with self.lock_tx:
            self.m.mav.set_attitude_target_send(
                self.t_boot_ms(), self.sys, self.comp, 0b00000111, q, 0.0, 0.0, 0.0, float(thrust))

    def edad_telemetria(self, t_sim):
        """Antiguedad de la ultima muestra de altura del dron [s]."""
        tb_pos, _ = self.pos.ultimo()
        tb = self.sync.a_boot(t_sim)
        return float("nan") if tb_pos is None or tb is None else tb - tb_pos

    def enviar_pva(self, p_ned, v_ned, a_ned, yaw):
        """Posicion + velocidad + aceleracion: el PID de posicion de ArduPilot sigue la
        referencia y nuestra a_ff/v_ref entran como feedforward (modo alternativo)."""
        mav = self.mavutil.mavlink
        with self.lock_tx:
            self.m.mav.set_position_target_local_ned_send(
                self.t_boot_ms(), self.sys, self.comp, mav.MAV_FRAME_LOCAL_NED,
                mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE,
                *[float(x) for x in p_ned], *[float(x) for x in v_ned],
                *[float(x) for x in a_ned], yaw, 0)

    def mantener_posicion(self, ned, yaw):
        mav = self.mavutil.mavlink
        mask = (mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        with self.lock_tx:
            self.m.mav.set_position_target_local_ned_send(
                self.t_boot_ms(), self.sys, self.comp, mav.MAV_FRAME_LOCAL_NED, mask,
                float(ned[0]), float(ned[1]), float(ned[2]), 0, 0, 0, 0, 0, 0, yaw, 0)

    def desarmar_forzado(self):
        self.comando(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)

    def cambiar_modo(self, num):
        with self.lock_tx:
            self.m.mav.set_mode_send(self.sys, self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                     int(num))

    def modo_land(self):
        self.cambiar_modo(MODOS["LAND"])

    def estado(self, t_sim):
        """Posicion/velocidad NED extrapoladas a t_sim y actitud actual."""
        tb_pos, x = self.pos.ultimo()
        _, att = self.att.ultimo()
        if x is None or att is None:
            return None
        tb = self.sync.a_boot(t_sim)
        # hasta 0.35 s: MAVProxy por UART retiene la telemetria hasta ~0.3 s (F450, 9 nov)
        dt = 0.0 if tb is None else min(max(tb - tb_pos, 0.0), 0.35)
        return x[:3] + x[3:] * dt, x[3:].copy(), att

    def cerrar(self):
        self.vivo = False


# ==========================================================================
# Aterrizaje
# ==========================================================================
class Aterrizaje:
    def __init__(self, a, entradas, veh):
        self.a, self.ent, self.veh = a, entradas, veh
        # camara y geometria: por defecto las de Gazebo; el dron real las pasa en el
        # namespace (real/aterrizaje_real.py las lee de config_dron.json)
        K_cam = getattr(a, "K", None)
        dist_cam = getattr(a, "dist", None)
        self.pad = DetectorPad(a.lado_grande, a.lado_chico,
                               K_=K_IDEAL if K_cam is None else K_cam,
                               dist=DIST_IDEAL if dist_cam is None else dist_cam,
                               centro_chico=getattr(a, "centro_chico", None),
                               preferir=a.preferir)
        R_cam = getattr(a, "R_cam", None)
        t_cam = getattr(a, "t_cam", None)
        self.R_cam = R_FRD_CV if R_cam is None else np.asarray(R_cam, float)
        self.K_cam = np.asarray(K_IDEAL if K_cam is None else K_cam, float)
        self.dist_cam = np.asarray(DIST_IDEAL if dist_cam is None else dist_cam, float)
        self.img_wh = None              # tamano de la imagen (lo pone el hilo de vision)
        self.ult_vista = None           # (hora, pad en el marco nivelado, posicion en la imagen)
        self.n_limite_campo = 0
        self.t_cam = np.array([0.0, 0.0, CAM_BAJO_BASE]) if t_cam is None else np.asarray(t_cam, float)
        alt_patas = getattr(a, "alt_patas", None)
        self.alt_patas = ALT_PATAS if alt_patas is None else float(alt_patas)
        # salida 'actitud' (GUIDED_NOGPS): no hay posicion X-Y del dron, el control
        # horizontal es relativo al pad y solo se usa la altura del autopiloto
        self.actitud = a.salida == "actitud"
        self.relativo = self.actitud or a.relativo
        self.modo_esperado = GUIDED_NOGPS if self.actitud else GUIDED
        self.al_tocar = a.al_tocar or ("piloto" if self.actitud else "desarmar")
        # salida actitud: PD horizontal sobre el lazo de actitud del Pixhawk (retraso 0.15-0.5 s
        # + ~0.1 s de vision y enlace). wn 0.8, zeta 1.0 deja >= 31 grados de margen de fase en
        # todo ese rango; wn 2.0 (la de velacc) o Kp 1.2 / Kd 0.8 quedan cerca de oscilar
        # salida actitud (F450, vuelos del 12 nov): wn 1.0 / zeta 0.9 (Kp 1.0, Kd 1.8) + integral.
        # Con wn 0.8 y sin integral, el sesgo (trim ~0.06 m/s^2) y la perturbacion medidos
        # dejarian el dron a ~15 cm del centro (LEEME_REAL.md, 2.6)
        self.wn_xy = a.wn_xy if a.wn_xy is not None else (1.0 if self.actitud else 2.0)
        self.zeta_xy = a.zeta_xy if a.zeta_xy is not None else 0.9
        self.ki_xy = a.ki_xy if a.ki_xy is not None else (0.3 if self.actitud else 0.0)
        self.adelanto_z = a.adelanto_z if a.adelanto_z is not None else \
            (0.25 if self.actitud else a.adelanto)
        self.v_sube, self.v_baja = a.v_sube, a.v_baja
        w = 2 * math.pi * a.freq
        # --estimador auto (16 nov 2026): Z arranca con 'ca' y pasa al armonico cuando el
        # periodo medido en linea es confiable (el control no conoce la frecuencia)
        self.est_auto = a.estimador == "auto"
        q_z = a.q_ca if a.estimador in ("ca", "auto") else a.q_harm
        # X-Y (8 nov 2026): con salida actitud (sin posicion del dron) el estimador relativo
        # con la aceleracion del dron como entrada; con posicion, aceleracion constante
        est_xy = getattr(a, "estimador_xy", None) or ("rel" if self.relativo else "ca")
        if est_xy == "rel" and not self.relativo:
            raise SystemExit("--estimador-xy rel es para el control relativo al pad "
                             "(--salida actitud o --relativo)")
        self.est_xy = est_xy
        self._kf_args = (w, q_z, a.q_xy if est_xy == "cv" else a.q_xy_ca)
        self.k_ff_acc_xy = a.k_ff_acc_xy
        # feedforward en Z: con 'ca' la aceleracion estimada es casi ruido y la velocidad
        # sale con ganancia > 1 cerca de 0.5 Hz (README, seccion 7): por defecto 0 y 0.5
        def auto(valor, armonico, ca):
            return valor if valor is not None else (ca if a.estimador in ("ca", "auto") else armonico)
        self.k_ff_acc = auto(a.k_ff_acc, 1.0, 0.0)
        self.k_ff_vel = auto(a.k_ff_vel, 1.0, 0.5)
        self.cola = collections.deque()
        self.pend_vis = collections.deque()
        self.lock = threading.Lock()
        self.stats = collections.Counter()
        self.edades_img = collections.deque(maxlen=20000)
        self.n_img_vieja = 0
        self.aviso_img = False
        self.t_ult_med = None
        self.n_med = 0
        # al perder el pad (9 nov 2026): 'devolver' = quieto y el control vuelve al piloto
        # (dron real: el piloto vuela a mano y activa la secuencia con GUIDED_NOGPS)
        self.al_perder = a.al_perder_pad or ("devolver" if self.actitud else "buscar")
        # sincronia por fase (16 nov 2026): periodo y fase medidos en linea; dura todo el vuelo
        self.fase_est = EstimadorFase(quieta=a.sync_quieta)
        self.sync_fase = a.sync and a.sync_modo == "fase"
        self.modo_piloto = MODOS[a.modo_piloto]
        self._reiniciar_estimacion()
        self.ult_id = 0
        self.ult_hcam = float("nan")
        self.vivo = True
        self.hilo_vis = threading.Thread(target=self._vision, daemon=True)
        # altura creible (MonitorAltura) y altura de la plataforma medida (para la prueba
        # "camara": si la vz del EKF esta mal, la plataforma parece moverse a esa velocidad)
        self.monitor = None if a.sin_monitor else MonitorAltura(
            veh, dif=a.mon_dif, clip=a.mon_clip, var=a.mon_var, vib=a.mon_vib)
        self.z_meds = collections.deque(maxlen=120)
        self.vplat_desde = None
        perdida = getattr(a, "perdida_det", 0.0) or 0.0
        self.perdida = PerdidaDeteccion(perdida, a.rafaga_det, getattr(a, "semilla_perdida", None)) \
            if perdida > 0 else None

    # ---------------- vision (hilo propio) ----------------
    def _vision(self):
        visto = 0
        while self.vivo:
            n, t_img, gris = self.ent.ultima_imagen()
            if n == visto or gris is None:
                self._emparejar()
                time.sleep(0.002)
                continue
            visto = n
            self.stats["imagenes"] += 1
            self.img_wh = (gris.shape[1], gris.shape[0])
            # edad de la imagen al empezar a procesarla (reloj de Gazebo o de la Pi). Si
            # crece, hay una cola en la entrega de mensajes y la vision llega tarde
            ahora = self.ent.t_sim()
            if ahora is not None and t_img is not None:
                e_img = ahora - t_img
                r = self.ent.retraso() if hasattr(self.ent, "retraso") else None
                if r is not None:
                    e_img += max(r, 0.0)
                self.edades_img.append(e_img)
                self.n_img_vieja = self.n_img_vieja + 1 if e_img > 0.15 else 0
                if self.n_img_vieja == 30 and not self.aviso_img:
                    self.aviso_img = True
                    print(f"AVISO: las imagenes llegan con {e_img:.2f} s de atraso. Si sigue asi, "
                          "baja update_rate de la camara a 30 (README, seccion 11.2).")
            dets = self.pad.detectar(gris)
            if self.perdida is not None and self.perdida.descartar():
                self.stats["descartadas"] += 1
                continue
            if not dets:
                continue
            tb = self.veh.sync.a_boot(t_img)
            if tb is None:
                continue
            d = dets[0]
            if self.relativo:
                # X-Y relativo al pad: no usa la posicion del dron, solo su actitud, asi que
                # se actualiza de inmediato con la actitud mas reciente; la Z espera la
                # telemetria de su instante (esperar tambien la X-Y le agregaba retraso al
                # lazo horizontal: prueba offline del 10 nov)
                x = self.veh.pos.en(tb)
                att = self.veh.att.en(tb)
                if x is not None and att is not None:
                    self._medicion(t_img, x, att, d, ejes=(0, 1))
                self.pend_vis.append((t_img, tb, d, (2,)))
            else:
                self.pend_vis.append((t_img, tb, d, (0, 1, 2)))
            self._emparejar()

    def _emparejar(self):
        """Junta cada deteccion con la altura y la actitud del dron en el instante de la
        foto. Si esa telemetria todavia no llega (MAVProxy la retiene hasta ~0.3 s en el
        F450 por UART), la deteccion espera; si pasan --espera-tel s, se usa la ultima
        muestra extrapolada con su velocidad. Antes del 10 nov se usaba la ultima muestra
        sin esperar: con el dron bajando a 0.5 m/s y 0.2 s de retraso, 10 cm de error."""
        while self.pend_vis:
            t_img, tb, d, ejes = self.pend_vis[0]
            tb_pos, x_ult = self.veh.pos.ultimo()
            tb_att, _ = self.veh.att.ultimo()
            if tb_pos is None or tb_att is None:
                return
            listo = tb_pos >= tb - 0.005 and tb_att >= tb - 0.005
            ahora = self.ent.t_sim()
            vencido = ahora is not None and ahora - t_img > self.a.espera_tel
            if not (listo or vencido):
                return
            self.pend_vis.popleft()
            x = self.veh.pos.en(tb)
            att = self.veh.att.en(tb)
            if x is None or att is None:
                continue
            if tb > tb_pos:                                 # vencido: extrapolar la altura
                x = x.copy()
                x[:3] += x[3:] * min(tb - tb_pos, self.a.espera_tel)
                self.stats["sin_tel"] += 1
            self._medicion(t_img, x, att, d, ejes)

    def _medicion(self, t_img, x, att, d, ejes=(0, 1, 2)):
        frd = self.R_cam @ d["punto_cv"] + self.t_cam
        rel = R_ned_frd(*att) @ frd
        if 0 in ejes and self.img_wh is not None:
            # para el piloto: donde esta el pad (marco del dron nivelado) y en la imagen
            nivel = R_ned_frd(att[0], att[1], 0.0) @ frd
            uv = np.mean(np.asarray(d["esquinas"], float).reshape(-1, 2), axis=0)
            W, H = self.img_wh
            self.ult_vista = (time.time(), nivel, (2 * uv[0] / W - 1, 2 * uv[1] / H - 1))
        base = x[:3].copy()
        if self.relativo:           # sin posicion X-Y del dron: plataforma relativa
            base[:2] = 0.0
        ned = base + rel
        z = np.array([ned[0], ned[1], -ned[2]])          # N, E, arriba
        h = float(d["punto_cv"][2])
        k = max(1.0, self.a.px_ref / max(d["lado_px"], 1.0))   # marcador pequeno en la imagen
        sxy = (0.003 + 0.010 * h) * k * self.a.r_xy_escala
        # profundidad (Z): su error crece como 1/lado_px (18 nov 2026). El ID 2 de 2 cm a
        # 0.5-1.0 m mide 22-40 px: en B4 dio 3x la dispersion del ID 1 y +2.7 cm de sesgo, y
        # con el mismo peso que el ID 1 cada cambio de ID movia la altura estimada y el dron
        # oscilaba en vertical (README 15.1). Con --px-ref-z el ID 1 no cambia (>= 150 px
        # hasta 1.2 m) y el ID 2 pesa poco en Z hasta muy cerca del pad.
        kz = max(1.0, self.a.px_ref_z / max(d["lado_px"], 1.0))
        sz = (0.005 + 0.020 * h) * max(k, kz)
        R = np.array([sxy**2, sxy**2, sz**2]) + 0.005**2
        for i in range(3):
            if i not in ejes:
                R[i] = SIN_EJE
        with self.lock:
            self.cola.append((t_img, z, R, d["id"], h, kz <= 1.0))
        if 2 in ejes:
            self.stats[f"id{d['id']}"] += 1

    # ---------------- utilidades ----------------
    def _reiniciar_estimacion(self):
        """Filtro, sincronia y cola de mediciones nuevos (al empezar cada intento)."""
        a = self.a
        w, q_z, q_xy = self._kf_args
        with self.lock:
            self.kf = PlatformKF(w, q_z, q_xy, "ca" if self.est_auto else a.estimador,
                                 modelo_xy=self.est_xy,
                                 entrada=self._a_dron if self.est_xy == "rel" else None)
            self.cresta = SincroContacto(modo=a.sync_modo, ventana=a.sync_ventana,
                                         quieta=a.sync_quieta, delta_min=a.sync_delta,
                                         frac=a.sync_frac, nivel=a.sync_nivel, t_max=a.sync_max)
            self.cola.clear()
            self.pend_vis.clear()
            self.t_ult_med = None
            self.t_ult_xy = None
            self.n_med = 0
            self.n_limite_campo = 0

    def _quieto(self):
        """Un comando de 'quedarse quieto': nivelado y sin subir ni bajar (actitud) o
        mantener la posicion (salidas con posicion)."""
        est = self.veh.estado(self.ent.t_sim())
        if est is None:
            return
        pos, _, att = est
        if self.actitud:
            self.veh.enviar_actitud(0.0, 0.0, float(att[2]), 0.5)
        else:
            self.veh.mantener_posicion(pos, float(att[2]))

    def _texto_pad(self):
        """Donde ve el pad la camara, para el piloto (o para centrar con MAVProxy en SITL)."""
        uv = self.ult_vista
        if uv is None or time.time() - uv[0] > 0.5:
            return "pad: no se ve"
        _, nivel, (fu, fv) = uv
        borde = max(abs(fu), abs(fv))
        estado = "CENTRADO, listo para activar" if borde <= self.a.zona_activacion else \
            "CERCA DEL BORDE de la imagen: centra el dron antes de activar"
        return (f"pad a {nivel[0]:+.2f} m adelante, {nivel[1]:+.2f} m a la derecha, "
                f"{nivel[2]:.2f} m abajo; en la imagen al {borde * 100:.0f} % del centro al borde "
                f"-> {estado}  (SITL: position {nivel[0]:.2f} {nivel[1]:.2f} 0)")

    def _registrar_sin_lazo(self, res, motivo):
        """Fila en resumen.csv para intentos que no llegaron al lazo (sin_pad, cancelado)."""
        a = self.a
        fila = dict(fecha=time.strftime("%Y-%m-%d %H:%M:%S"), resultado=res,
                    estimador=a.estimador, sync=int(a.sync), etiqueta=a.etiqueta,
                    estimador_xy=self.est_xy, freq=a.freq, salida=a.salida,
                    modo=f"activacion: {motivo}")
        try:
            os.makedirs(a.logdir, exist_ok=True)
            agregar_resumen(os.path.join(a.logdir, "resumen.csv"), fila)
        except OSError as e:
            print(f"No pude escribir resumen.csv: {e}")
        return fila

    def _devolver(self, motivo):
        """Quieto ~0.3 s y luego el modo del piloto (--modo-piloto). El piloto recupera el
        control; para otro intento, vuelve a poner el modo autonomo con el radio."""
        if self.a.solo_observar:
            return
        nombre = NOMBRE_MODO.get(self.modo_piloto, str(self.modo_piloto))
        print(f"{motivo}: me quedo quieto y devuelvo el control al piloto en {nombre}.")
        for _ in range(6):
            self._quieto()
            time.sleep(0.05)
        for intento in range(3):
            self.veh.cambiar_modo(self.modo_piloto)
            t_lim = time.time() + 1.0
            while time.time() < t_lim:
                if self.veh.modo == self.modo_piloto:
                    print(f">>> CONTROL DEVUELTO AL PILOTO ({nombre}). Para reintentar: "
                          f"{NOMBRE_MODO[self.modo_esperado]} con el radio.")
                    return
                self._quieto()
                time.sleep(0.05)
        print(f"!!! El autopiloto no acepto {nombre}: sigo nivelado y manteniendo altura. "
              "PILOTO: cambia de modo con el radio.")
        for _ in range(40):
            if self.veh.modo != self.modo_esperado:
                return
            self._quieto()
            time.sleep(0.05)

    def _pixel_pad(self, rel_ned, att):
        """Pixel (u, v) donde se veria el centro del pad con la actitud att, o None si queda
        detras de la camara. rel_ned: pad - base_link en NED [m]."""
        frd = R_ned_frd(*att).T @ rel_ned
        pc = self.R_cam.T @ (frd - self.t_cam)
        if pc[2] <= 0.05:
            return None
        uv, _ = cv2.projectPoints(pc.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                                  self.K_cam, self.dist_cam)
        return uv.reshape(2), float(pc[2])

    def _limitar_por_campo(self, roll_c, pitch_c, att, rel_ned):
        """Limite de inclinacion por el campo de vision (10 nov 2026). Con la camara hacia
        abajo, inclinarse hacia el pad para acercarse hace que la camara mire hacia atras y
        el pad se salga por el borde (Gazebo 10 nov: pad a 57 cm a 2.2 m de altura, 3 grados
        de cabeceo y se perdio). Si el pad se saldria con el comando, se reduce la inclinacion
        (misma direccion) hasta que quede dentro con margen. Si ni nivelado queda dentro, no
        se toca el comando."""
        if self.img_wh is None:
            return roll_c, pitch_c
        W, H = self.img_wh
        lado = self.a.lado_grande

        def dentro(r, p):
            res = self._pixel_pad(rel_ned, (r, p, float(att[2])))
            if res is None:
                return False
            (u, v), z = res
            m = 0.75 * lado * self.K_cam[0, 0] / z + self.a.margen_campo_px   # medio diagonal + margen
            return m <= u <= W - 1 - m and m <= v <= H - 1 - m

        if dentro(roll_c, pitch_c) or not dentro(0.0, 0.0):
            return roll_c, pitch_c
        lo, hi = 0.0, 1.0
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            if dentro(mid * roll_c, mid * pitch_c):
                lo = mid
            else:
                hi = mid
        self.n_limite_campo += 1
        return lo * roll_c, lo * pitch_c

    def _a_dron(self, t):
        """Aceleracion horizontal del dron [a_N, a_E] en el instante t (reloj de simulacion)
        a partir de su actitud: con la altura mantenida, el empuje vale g / (cos roll cos
        pitch) y su parte horizontal es -g R[:2, 2] / R[2, 2]. Es la entrada del estimador
        'rel'. Sin ATTITUDE devuelve None."""
        tb = self.veh.sync.a_boot(t)
        att = None if tb is None else self.veh.att.en(tb)
        if att is None:
            return None
        R = R_ned_frd(*att)
        return -G * R[:2, 2] / max(R[2, 2], 0.5)

    def _consumir_mediciones(self, t):
        with self.lock:
            meds = list(self.cola)
            self.cola.clear()
        n = 0
        for t_img, z, R, idm, h, z_fiable in meds:
            self.kf.predict_to(t)
            lag = max(t - t_img, 0.0)
            con_xy = R[0] < SIN_EJE
            # pad recuperado tras mas de --t-nivelar + --t-seguir-sin-pad sin verlo (9 nov):
            # X-Y se reinicia con la medicion (la velocidad se puso en 0 mientras no se veia;
            # el dron y la plataforma siguieron moviendose)
            if con_xy and self.t_ult_xy is not None and self.kf.init and \
                    t_img - self.t_ult_xy > self.a.t_nivelar + self.a.t_seguir_sin_pad:
                self.kf.reiniciar_xy(z, R)
                R = R.copy()
                R[0] = R[1] = SIN_EJE
                self.stats["reinicios_xy"] += 1
            self.kf.update(z, R, lag)
            if con_xy:
                self.t_ult_xy = t_img if self.t_ult_xy is None else max(self.t_ult_xy, t_img)
            if R[2] >= SIN_EJE:              # parcial (solo X-Y): la completa llega despues
                continue
            self.z_meds.append((t_img, float(z[2])))
            # el periodo y la fase se miden de las mediciones (camara + altura del dron), no de
            # la salida del filtro: con --estimador auto el filtro usa ese periodo
            # (solo marcadores con profundidad fiable: el ID 2 lejano desplaza crestas y valles)
            if z_fiable:
                self.fase_est.observar(t_img, float(z[2]))
            self.t_ult_med = t_img
            self.ult_id, self.ult_hcam = idm, h
            self.n_med += 1
            n += 1
        return n

    def _revisar_altura(self, t, previo=False):
        """MonitorAltura + prueba de la camara. -> (fallas, avisos, dif, vib_z, v_plat)."""
        fallas, avisos = [], []
        dif = vib_z = v_plat = math.nan
        if self.monitor is not None:
            fallas, avisos = self.monitor.revisar(self.veh.sync.a_boot(t), previo)
            dif, vib_z = self.monitor.dif, self.monitor.vib_z
            # camara: altura del dron - distancia al pad = altura de la plataforma. La
            # plataforma no pasa de ~0.5 m/s (0.15 m a 0.5 Hz); mas rapido = altura mala
            zm = [m for m in list(self.z_meds) if t - 0.5 <= m[0] <= t]
            if len(zm) >= 10 and zm[-1][0] - zm[0][0] > 0.3:
                v_plat = MonitorAltura._pendiente([m[0] for m in zm], [m[1] for m in zm])
                if abs(v_plat) > self.a.mon_vplat:
                    self.vplat_desde = t if self.vplat_desde is None else self.vplat_desde
                    if t - self.vplat_desde >= 0.3:
                        fallas.append(f"la plataforma parece moverse a {v_plat:+.1f} m/s "
                                      "(altura del dron - distancia de la camara)")
                else:
                    self.vplat_desde = None
        return fallas, avisos, dif, vib_z, v_plat

    def _esperar(self, cond, msg, periodo=5.0):
        t0 = time.time()
        while not cond():
            if time.time() - t0 > periodo:
                print(msg)
                t0 = time.time()
            time.sleep(0.05)

    # ---------------- programa principal ----------------
    def correr(self):
        a, veh, ent = self.a, self.veh, self.ent
        self._esperar(lambda: ent.t_sim() is not None,
                      "Esperando el reloj de Gazebo (el mundo debe estar en Play)...")
        if hasattr(veh, "elegir_fuente"):
            fuente = veh.elegir_fuente()
            print(f"Altura del dron desde: {fuente}")
            if fuente is None:
                raise SystemExit("El autopiloto no publica LOCAL_POSITION_NED, GLOBAL_POSITION_INT "
                                 "ni VFR_HUD")
            if fuente != "local" and not self.relativo:
                raise SystemExit(f"Con la fuente '{fuente}' no hay posicion X-Y del dron: usa "
                                 "--salida actitud (GUIDED_NOGPS) o --relativo")
        if hasattr(veh, "tasa"):
            # a 4 Hz (stream de MAVProxy) la edad de la telemetria pasa de --t-tel-max y el
            # filtro vertical trabaja con datos de hasta 0.25 s: hay que tener ~50 Hz.
            # Ademas se comprueba que el reloj de las imagenes (Gazebo o la Pi) y el del
            # autopiloto avancen igual: si no, cada imagen se empareja con una posicion del
            # dron equivocada (p. ej. SITL reiniciado sin reiniciar Gazebo: sin lock-step)
            # Primero se espera el primer ATTITUDE (hasta 5 s): con --fuente-z explicito
            # elegir_fuente() no espera, y tb0 se tomaba antes de que llegara -> "No llega
            # ATTITUDE" en 3 de 3 arranques en WSL2 (16 nov). Si no llega, el chequeo de
            # abajo lo reporta igual que antes.
            t_esp = time.time()
            while veh.att.ultimo()[0] is None and time.time() - t_esp < 5.0:
                time.sleep(0.05)
            tg0, tb0 = ent.t_sim(), veh.att.ultimo()[0]
            time.sleep(2.5)
            tg1, tb1 = ent.t_sim(), veh.att.ultimo()[0]
            hz, hz_att = veh.tasa(), veh.tasa("att")
            print(f"Telemetria: {fuente} a {hz:.0f} Hz, ATTITUDE a {hz_att:.0f} Hz")
            problemas = []
            minimo = getattr(a, "tasa_min", None)
            if minimo and min(hz, hz_att) < minimo:
                problemas.append(f"La telemetria llega a menos de {minimo:.0f} Hz. Revisa que "
                                 "MAVProxy reenvie SET_MESSAGE_INTERVAL (o sube SR/MAVx_* en el "
                                 "Pixhawk).")
            if None not in (tg0, tg1, tb0, tb1) and tb1 - tb0 > 0.2:
                razon = (tg1 - tg0) / (tb1 - tb0)
                # tolerancia: 10 % mas el retraso de entrega de la telemetria (MAVProxy por UART
                # la retiene hasta ~0.3 s; tb1 es el ultimo ATTITUDE procesado). Con 0.1 fijo,
                # una retencion al final de la ventana daba 1.12 y el script no volaba (17 nov)
                tol = 0.1 + 0.35 / (tb1 - tb0)
                print(f"Relojes: camara/autopiloto = {razon:.3f} (debe ser ~1, tolerancia {tol:.2f})")
                if abs(razon - 1.0) > tol:
                    problemas.append(f"El reloj de la camara avanza {razon:.2f} veces lo que el "
                                     "del autopiloto. En simulacion: Gazebo y SITL no estan "
                                     "sincronizados (cierra los dos y abre primero Gazebo y "
                                     "luego SITL).")
            elif tb1 is None or tb0 is None or tb1 - tb0 <= 0.2:
                problemas.append("No llega ATTITUDE del autopiloto.")
            for txt in problemas:
                if not a.solo_observar:
                    raise SystemExit(txt + " No vuelo asi.")
                print("AVISO:", txt)
        self._esperar(lambda: veh.estado(ent.t_sim()) is not None and veh.sync.off is not None,
                      "Esperando altura y ATTITUDE del autopiloto (EKF listo?)...")
        if self.actitud:
            self._parametros_actitud()
        self.hilo_vis.start()
        nombre = NOMBRE_MODO[self.modo_esperado]
        if self.al_perder == "devolver" and not a.solo_observar:
            print(f"Al perder el pad (o no verlo al empezar): quieto y control al piloto en "
                  f"{a.modo_piloto}. Ciclo: el piloto vuela, pone {nombre} con el pad centrado "
                  f"para aterrizar; si se pierde el pad, el control vuelve a {a.modo_piloto}.")
        try:
            while True:
                res = self._intento()
                if a.un_intento or a.solo_observar or res is None:
                    return res
                if res.get("resultado") not in ("devuelto", "cancelado", "sin_pad"):
                    return res
                print(f"\n---- Intento terminado ({res['resultado']}). Esperando el siguiente: "
                      f"el piloto vuelve a poner {nombre} (Ctrl+C para salir) ----\n")
                # el piloto tiene el control: espera a que salga del modo autonomo
                while veh.armado and veh.modo == self.modo_esperado:
                    time.sleep(0.05)
        except KeyboardInterrupt:
            print("\nInterrumpido por el usuario.")
            self._mantener()
            return None
        finally:
            self.vivo = False

    def _intento(self):
        """Espera el modo autonomo (lo pone el piloto con el pad centrado), busca el pad y
        aterriza. Si no lo ve en --t-buscar s o lo pierde, devuelve el control (9-10 nov)."""
        a, veh, ent = self.a, self.veh, self.ent
        if not a.solo_observar:
            nombre = NOMBRE_MODO[self.modo_esperado]
            ayuda = ("  En MAVProxy: mode guided / arm throttle / takeoff 2 / position 1.5 0 0"
                     if not self.actitud else
                     "  El script no arma ni cambia de modo: el piloto vuela el dron hasta tener "
                     "el pad en la imagen\n  y pone GUIDED_NOGPS con el radio (en SITL: "
                     "mode guided / arm throttle / takeoff 2 / position 1.5 0 0 / rc 3 1500 / "
                     "mode GUIDED_NOGPS)")
            # mientras se espera (el piloto vuela en STABILIZE / ALT_HOLD) ya se revisa la
            # altura del EKF: con el Pixhawk montado rigido (10 nov) la vz se fue en ~1 s tras
            # despegar, y al pasar a GUIDED_NOGPS o ALT_HOLD el propio Pixhawk subio el dron
            t_aviso = -1e9
            t_msg = 0.0
            while not (veh.armado and veh.modo == self.modo_esperado):
                if time.time() - t_msg > 2.0:
                    print(f"Esperando dron ARMADO y en {nombre}. {self._texto_pad()}")
                    if t_msg == 0.0:
                        print(ayuda)
                    t_msg = time.time()
                if veh.armado and self.monitor is not None and ent.t_sim() is not None:
                    fallas, _, _, _, _ = self._revisar_altura(ent.t_sim(), previo=True)
                    if fallas and time.time() - t_aviso > 2.0:
                        print("*** ALTURA DEL EKF NO CREIBLE (" + "; ".join(fallas) + "): NO pasar a "
                              f"{nombre} ni a ALT_HOLD; aterrizar en STABILIZE y revisar la vibracion.")
                        t_aviso = time.time()
                time.sleep(0.05)
            print(f"Secuencia activada. {self._texto_pad()}")
        self._reiniciar_estimacion()
        print("Buscando el pad ...")
        t_ini = t_ini_busqueda = ent.t_sim()
        t_env = 0.0
        while True:
            t = ent.t_sim()
            self._consumir_mediciones(t)
            if self.n_med >= 15:
                break
            if not a.solo_observar and veh.modo != self.modo_esperado:
                print("El piloto cambio de modo mientras buscaba el pad.")
                return self._registrar_sin_lazo("cancelado", "el piloto cambio de modo")
            if self.al_perder == "devolver" and not a.solo_observar:
                if time.time() - t_env > 0.05:
                    self._quieto()
                    t_env = time.time()
                if t - t_ini > a.t_buscar:
                    self._devolver(f"Sin pad en la imagen {a.t_buscar:.1f} s despues de "
                                   f"activar la secuencia")
                    return self._registrar_sin_lazo("sin_pad", f"sin pad en {a.t_buscar:.1f} s")
            elif t - t_ini_busqueda > 30 and self.n_med == 0:
                print("  Sin detecciones en 30 s simulados: el pad no esta en la imagen? "
                      "(ver_camara.py lo muestra)")
                t_ini_busqueda = t
            time.sleep(0.01)
        print(f"Pad detectado (ID {self.ult_id}). Estimador inicializado.")
        if self.monitor is not None:
            disp = self.monitor.disponibles()
            faltan = [k for k, ok in disp.items() if not ok]
            if faltan:
                print(f"AVISO: monitor de altura sin {', '.join(faltan)} (no llegan esos mensajes); "
                      "esas pruebas no se hacen.")
            # 1 s revisando antes de tomar el control: con la altura del EKF mal no se vuela
            t_fin = ent.t_sim() + 1.0
            fallas = []
            dif = vib_z = math.nan
            t_env = 0.0
            while ent.t_sim() < t_fin:
                self._consumir_mediciones(ent.t_sim())
                fallas, _, dif, vib_z, _ = self._revisar_altura(ent.t_sim(), previo=True)
                if fallas:
                    break
                if self.al_perder == "devolver" and not a.solo_observar and \
                        time.time() - t_env > 0.05:
                    self._quieto()
                    t_env = time.time()
                time.sleep(0.02)
            print(f"Altura del EKF: diferencia con el barometro {dif:+.2f} m/s, vibracion Z "
                  f"{vib_z:.0f} m/s^2")
            if fallas:
                txt = "; ".join(fallas)
                if not a.solo_observar:
                    if self.al_perder == "devolver":
                        self._devolver(f"Altura del EKF no creible ({txt})")
                    raise SystemExit(f"NO TOMO EL CONTROL: altura del EKF no creible ({txt}). "
                                     "PILOTO: STABILIZE y aterrizar (ALT_HOLD tambien usa el EKF). "
                                     "Revisar el montaje del Pixhawk (vibracion).")
                print(f"AVISO: altura del EKF no creible ({txt})")
        return self._lazo()

    def _parametros_actitud(self):
        """Lee del autopiloto lo que necesita la salida 'actitud' y para si algo no cuadra."""
        veh = self.veh
        if not hasattr(veh, "leer_param"):
            return
        go = veh.leer_param("GUID_OPTIONS")
        if go is not None and int(go) & 8:
            raise SystemExit(f"GUID_OPTIONS = {int(go)}: el bit 3 (8) hace que el empuje sea empuje "
                             "y no tasa de ascenso. Este script necesita el bit 3 en 0.")
        if self.v_sube is None or self.v_baja is None:
            up = veh.leer_param("WP_SPD_UP")
            dn = veh.leer_param("WP_SPD_DN")
            if up is None or dn is None:            # nombres anteriores, en cm/s
                up = veh.leer_param("WPNAV_SPEED_UP")
                dn = veh.leer_param("WPNAV_SPEED_DN")
                up = None if up is None else up / 100.0
                dn = None if dn is None else dn / 100.0
            self.v_sube = self.v_sube or up or 2.5
            self.v_baja = self.v_baja or dn or 1.5
        fs = veh.leer_param("FS_GCS_ENABLE")
        to = veh.leer_param("GUID_TIMEOUT")
        print(f"Salida actitud: empuje = tasa de ascenso (sube {self.v_sube:.2f} m/s, baja "
              f"{self.v_baja:.2f} m/s a fondo), angulo max {self.a.ang_max:.1f} grados. "
              f"GUID_TIMEOUT {to}, FS_GCS_ENABLE {fs}")
        if fs is not None and int(fs) == 0 and not self.a.solo_observar:
            print("  AVISO: FS_GCS_ENABLE = 0: si se cae el enlace con la Pi no hay failsafe.")

    def _empuje(self, vz):
        """Tasa de ascenso deseada [m/s, arriba +] -> campo thrust de SET_ATTITUDE_TARGET."""
        th = 0.5 + 0.5 * vz / (self.v_sube if vz >= 0 else self.v_baja)
        return min(max(th, 0.0), 1.0)

    def _mantener(self):
        if self.a.solo_observar:
            return
        if self.actitud:
            if self.veh.armado:
                yaw = self.veh.estado(self.ent.t_sim())[2][2]
                for _ in range(5):
                    self.veh.enviar_actitud(0.0, 0.0, yaw, 0.5)
                    time.sleep(0.05)
                print("Dron nivelado y manteniendo altura en GUIDED_NOGPS. Toma el control con el radio.")
            return
        est = self.veh.estado(self.ent.t_sim())
        if est is not None and self.veh.armado:
            pos, _, att = est
            for _ in range(5):
                self.veh.mantener_posicion(pos, att[2])
                time.sleep(0.05)
            print("Dron manteniendo posicion en GUIDED. Controlalo desde MAVProxy.")

    def _lazo(self):
        a, veh, ent = self.a, self.veh, self.ent
        dtc = 1.0 / a.rate
        kxy, dxy = self.wn_xy**2, 2 * self.zeta_xy * self.wn_xy
        kz, dz = a.wn_z**2, 2 * a.zeta_z * a.wn_z
        Kp = np.array([kxy, kxy, kz])
        Kd = np.array([dxy, dxy, dz])
        Kpos = Kp / Kd          # = wn / (2 zeta): PD equivalente en cascada

        t0 = ent.t_sim()
        self._consumir_mediciones(t0)
        self.kf.predict_to(t0)
        n_med0 = self.n_med
        pos, vel, att = veh.estado(t0)
        yaw0 = float(att[2])
        p = np.array([pos[0], pos[1], -pos[2] - self.alt_patas])
        if self.relativo:
            p[:2] = 0.0
        h_ref = float(np.clip(p[2] - self.kf.p[2], a.h_commit, 2.5))
        fase = "alinear"
        aligned_since = None
        wait_since = None
        stall_since = None
        n_aborts = 0
        perdido_avisado = False
        sum_eh2, n_eh = 0.0, 0
        sum_exy2, sum_exy2_gt, n_exy, n_exy_gt = 0.0, 0.0, 0, 0
        n_xy_rechazos = 0
        t_maniobra = -1e9          # ultima vez que la plataforma acelero en X-Y
        t_xy_malo = None           # desde cuando no se cumplen las condiciones X-Y a h_commit
        t_espera_sync = math.nan
        plan_tc = None             # sincronia por fase: instante de contacto planeado
        bajando_plan = False       # ya empezo la bajada planeada desde la altura de espera
        fase_ini_comp = math.nan   # fase estimada al empezar el compromiso
        t_comp_ini = None          # inicio del compromiso (respaldo del contacto por tiempo)
        motivo_sync = ""
        n_sync_rechazos = 0
        res = None
        verdad_td = None
        t_next = t0
        t_rep = t0
        n_med_rep = 0
        a_cmd = np.zeros(3)
        cmd_act = (0.0, 0.0, 0.5)
        n_seg = 0
        contacto_piloto = False
        t_aviso_mon = -1e9
        mon_dif = mon_vib = mon_vplat = math.nan
        n_descentrado = 0
        int_xy = np.zeros(2)       # termino integral X-Y [m/s^2] (trim del dron, corriente de aire)
        trim_ap = np.zeros(2)      # trim del estimador rel: a_p promediado (2 s) con el pad a la vista

        os.makedirs(a.logdir, exist_ok=True)
        nombre = time.strftime("aterrizaje_%Y%m%d_%H%M%S.csv")
        ruta_log = os.path.join(a.logdir, nombre)
        flog = open(ruta_log, "w", newline="")
        log = csv.writer(flog)
        log.writerow(["t", "fase", "id", "h_cam", "pN", "pE", "pU", "vN", "vE", "vU",
                      "plat_N", "plat_E", "plat_U", "plat_vU", "plat_aU", "plat_c",
                      "h_est", "h_ref", "e_xy", "aN", "aE", "aU", "roll", "pitch", "yaw",
                      "gt_plat_U", "gt_plat_vU", "gt_dron_x", "gt_dron_y", "gt_dron_z", "gt_h",
                      "vcN", "vcE", "vcU", "edad_tel", "t_pc",
                      "seg", "roll_c", "pitch_c", "thrust", "mon_dif", "vib_z", "v_plat_cam",
                      "int_x", "int_y",
                      "plat_vN", "plat_vE", "plat_aN", "plat_aE", "adN", "adE",
                      "gt_plat_x", "gt_plat_y", "gt_exy"])
        modo = "SOLO OBSERVAR (no se envian comandos)" if a.solo_observar else \
            f"PD{'+FF' if not a.sin_ff else ''}{(' +sync ' + a.sync_modo) if a.sync else ''} salida={a.salida}"
        if a.estimador == "auto":
            txt_est = ("estimador auto (ca hasta medir el periodo en linea, despues armonico; "
                       "frecuencia desconocida)")
        elif a.estimador == "ca":
            txt_est = "estimador ca (aceleracion constante, frecuencia desconocida)"
        else:
            txt_est = f"estimador armonico, f = {a.freq} Hz"
        txt_est += {"rel": ", X-Y relativo al pad con la aceleracion del dron como entrada",
                    "ca": ", X-Y absoluto con aceleracion constante",
                    "cv": ", X-Y con velocidad constante"}[self.est_xy]
        if self.relativo and self.est_xy != "rel":
            txt_est += " (relativo al pad)"
        if not a.sin_limite:
            txt_est += ", limite de acercamiento activo"
        print(f"Control: {modo}. {txt_est}, 50 Hz de lazo. Log: {ruta_log}")

        try:
            while True:
                t = ent.t_sim()
                if t < t_next:
                    time.sleep(0.0005)
                    continue
                t_next = max(t_next + dtc, t - dtc)
                n_med_rep += self._consumir_mediciones(t)
                self.kf.predict_to(t)
                est = veh.estado(t)
                if est is None:
                    continue
                pos, vel, att = est
                p = np.array([pos[0], pos[1], -pos[2] - self.alt_patas])
                v = np.array([vel[0], vel[1], -vel[2]])
                if self.relativo:
                    p[:2] = 0.0
                    v[:2] = 0.0
                edad_tel = veh.edad_telemetria(t)
                pp, vp, ap = self.kf.p, self.kf.v, self.kf.a
                e_xy = math.hypot(pp[0] - p[0], pp[1] - p[1])
                h_est = p[2] - pp[2]
                # tiempo sin VER el pad: ultima imagen con deteccion (X-Y de inmediato), no la
                # ultima medicion completa, que espera la telemetria de su instante hasta
                # --espera-tel (con el retraso de MAVProxy, el pad "se perdia" 0.5 s estando a
                # la vista y se devolvia el control; r0, 16 nov). La telemetria vieja tiene su
                # propio limite (--t-tel-max)
                t_vista = max(x for x in (self.t_ult_med, self.t_ult_xy, t0) if x is not None)
                sin_med = t - t_vista
                h_dot = 0.0
                self.cresta.observar(t, pp[2])
                if sin_med >= a.t_nivelar:         # sin mediciones: prediccion vertical acotada
                    self.kf.frenar_z(a.v_max_plat_z)
                if self.est_auto and self.fase_est.listo():
                    P_est = self.fase_est.periodo()
                    zs = [z for _, z in self.fase_est.hist]
                    if self.kf.ax[2].model != "harmonic":
                        print(f"[{t - t0:6.2f} s] periodo medido {P_est:.2f} s "
                              f"({1.0 / P_est:.3f} Hz): Z pasa al modelo armonico")
                        if a.k_ff_acc is None:
                            self.k_ff_acc = 1.0
                        if a.k_ff_vel is None:
                            self.k_ff_vel = 1.0
                    self.kf.z_armonico(2 * math.pi / P_est, a.q_harm, 0.5 * (max(zs) + min(zs)))
                # X-Y: aceleracion de la plataforma acotada; a ciegas (> 0.15 s, tambien en el
                # compromiso) vale el trim aprendido, no el ultimo pico
                if self.kf.init:
                    self.kf.acotar_a_xy(a.a_max_plat_xy,
                                        (trim_ap / max(self.k_ff_acc_xy, 1e-6)) if sin_med > 0.15 and
                                        self.est_xy == "rel" else None)

                # ---------- altura del EKF creible (MonitorAltura) ----------
                # En el compromiso (< ~1 s para el contacto) solo se registra: cerca de la
                # superficie el efecto suelo mueve el barometro
                fallas, avisos, mon_dif, mon_vib, mon_vplat = self._revisar_altura(t)
                if fallas and fase != "compromiso":
                    txt = "; ".join(fallas)
                    if a.solo_observar:
                        if t - t_aviso_mon > 2.0:
                            print(f"[{t - t0:6.2f} s] AVISO altura del EKF no creible: {txt}")
                            t_aviso_mon = t
                    else:
                        print(f"[{t - t0:6.2f} s] ALTURA DEL EKF NO CREIBLE: {txt}.\n"
                              "   PILOTO: STABILIZE YA (ALT_HOLD y GUIDED usan la misma altura). "
                              "Dejo el dron nivelado.")
                        res = "altura_inconsistente"
                        break
                elif avisos and t - t_aviso_mon > 5.0:
                    print(f"[{t - t0:6.2f} s] AVISO: {'; '.join(avisos)}")
                    t_aviso_mon = t

                # ---------- maquina de estados (landing_sim.py) ----------
                # pad perdido con --al-perder-pad devolver (9 nov): quieto y control al piloto;
                # por debajo de --h-devolver-min primero sube (max 3 s)
                # 16 nov: antes de devolver, --t-recuperar s subiendo nivelado (mas arriba la
                # camara ve mas); si el pad reaparece, sigue solo
                if self.al_perder == "devolver" and fase != "compromiso" and \
                        sin_med > a.t_devolver + a.t_recuperar and \
                        (h_est >= a.h_devolver_min - 0.02 or sin_med > a.t_devolver + 3.0):
                    print(f"[{t - t0:6.2f} s] Pad perdido {sin_med:.2f} s en {fase} "
                          f"(h_est {h_est:.2f} m).")
                    res = "devuelto"
                    break
                if fase == "alinear":
                    if h_ref < a.h_hover:
                        h_dot = a.v_climb
                        h_ref = min(h_ref + h_dot * dtc, a.h_hover)
                    elif h_ref > a.h_hover:
                        h_dot = -a.v_descend
                        h_ref = max(h_ref + h_dot * dtc, a.h_hover)
                    if e_xy < a.align_tol and sin_med < a.t_perdido and \
                            abs(h_est - h_ref) < a.abort_h / 2:
                        aligned_since = t if aligned_since is None else aligned_since
                        if t - aligned_since >= a.align_time:
                            fase = "descenso"
                            print(f"[{t - t0:6.2f} s] -> descenso (e_xy {e_xy * 100:.1f} cm)")
                    else:
                        aligned_since = None
                    if sin_med > a.t_rendirse:
                        print(f"[{t - t0:6.2f} s] Pad perdido {sin_med:.1f} s: me rindo.")
                        res = "pad_perdido"
                        break
                elif fase == "descenso":
                    # --k-radio: solo se baja con el dron centrado para su altura; descentrado
                    # mantiene la altura (regla de aterrizar.py de Carlos, vuelo del 12 nov)
                    radio_ok = min(a.abort_tol, max(0.04, a.k_radio * h_est)) if a.k_radio > 0 \
                        else math.inf
                    centrado = e_xy < radio_ok
                    h_dot = -a.v_descend if centrado else 0.0
                    if self.sync_fase and h_ref <= a.h_espera + 1e-6:
                        # sincronia por fase (16 nov 2026): a --h-espera se baja solo segun el
                        # plan (para llegar a h_commit en --fase-compromiso) y sin detenerse.
                        # Se planea el INICIO del compromiso y no el contacto: la bajada dura lo
                        # previsto ((h - h_commit) / v_descend), pero el compromiso dura 0.9-2 s
                        # segun la fase (la plataforma sube hacia el dron o se aleja)
                        P = self.fase_est.periodo() if self.fase_est.listo() else None
                        quieta = self.fase_est.pico_a_pico() < a.sync_quieta and \
                            t - t0 > a.sync_ventana
                        if wait_since is None:
                            wait_since = t
                        if not centrado:
                            bajando_plan, plan_tc = False, None
                        elif quieta or t - wait_since > a.sync_max:
                            # sin oscilacion medible o sin poder arrancar en --sync-max s (el
                            # periodo aparece y desaparece, r5f: 71 s esperando): bajar ya
                            bajando_plan = True
                            motivo_sync = "plataforma quieta" if quieta else \
                                f"sin sincronia en {a.sync_max:.0f} s"
                        elif P is not None and not bajando_plan:
                            T_tot = max(h_ref - a.h_commit, 0.0) / a.v_descend
                            tc = self.fase_est.proximo(t, a.fase_compromiso, T_tot)
                            # no arrancar con el dron lejos de la referencia o con velocidad
                            # vertical relativa (sobrepaso al llegar a h_hover: abortaba por
                            # error de altura a los 0.5 s de bajar)
                            asentado = abs(h_est - h_ref) < a.abort_h / 2.0 and \
                                abs(v[2] - vp[2]) < 0.25
                            if a.fase_ventana > 0:
                                # 17 nov: ventana de fase. Se arranca en cuanto el dron esta asentado
                                # y bien centrado (--fase-tol-xy) si la fase de llegada a h_commit
                                # cae a +-ventana del objetivo. Con el instante exacto habia una sola
                                # oportunidad por periodo (10 s a 0.1 Hz) y, con el dron derivando
                                # +-10 cm por la perturbacion, Gazebo agotaba el tiempo (gz_v2)
                                f_lleg = self.fase_est.fase(t) + 360.0 * T_tot / P
                                d_fase = (f_lleg - a.fase_compromiso + 180.0) % 360.0 - 180.0
                                plan_tc = tc
                                bajando_plan = asentado and e_xy <= a.fase_tol_xy and \
                                    abs(d_fase) <= a.fase_ventana
                            elif plan_tc is not None and tc - plan_tc > 0.5 * P:
                                bajando_plan = asentado    # el instante planeado ya llego
                                plan_tc = None if not asentado else plan_tc
                            else:
                                plan_tc = tc
                                bajando_plan = asentado and tc - T_tot <= t + dtc
                            if bajando_plan:
                                motivo_sync = (f"bajada planeada desde la fase "
                                               f"{self.fase_est.fase(t):.0f} grados, periodo {P:.2f} s, "
                                               f"compromiso planeado a {a.fase_compromiso:.0f} grados")
                        h_dot = -a.v_descend if (centrado and bajando_plan) else 0.0
                    h_ref += h_dot * dtc
                    motivo = None
                    # con --k-radio, lejos de la plataforma se tolera mas error antes de abortar:
                    # el pad sigue en la imagen hasta ~0.35 x altura de la camara
                    tol_ab = max(a.abort_tol, a.k_radio * h_est * 1.2) if a.k_radio > 0 else a.abort_tol
                    # tolerancia lateral segun la altura (8 nov 2026): arriba la camara ve mas
                    # y un error transitorio en un vertice del zigzag no pone en riesgo nada
                    tol_ab = max(tol_ab, min(a.abort_tol_max, a.abort_tol + a.abort_tol_pend *
                                             max(h_est - a.abort_tol_h0, 0.0)))
                    if e_xy > tol_ab:
                        motivo = f"e_xy {e_xy * 100:.1f} cm > {tol_ab * 100:.0f} cm"
                    elif abs(h_est - h_ref) > a.abort_h:
                        motivo = f"error de altura {(h_est - h_ref) * 100:+.0f} cm"
                    elif sin_med > a.t_perdido:
                        motivo = f"sin deteccion {sin_med:.2f} s"
                    elif edad_tel > a.t_tel_max:
                        motivo = f"telemetria de {edad_tel:.2f} s"
                    if motivo:
                        fase = "alinear"
                        n_aborts += 1
                        aligned_since = None
                        wait_since = None
                        bajando_plan, plan_tc = False, None
                        print(f"[{t - t0:6.2f} s] ABORTO ({motivo}) -> alinear")
                    elif h_ref <= a.h_commit and self.sync_fase:
                        # bajada planeada: el compromiso empieza al llegar, si el dron esta
                        # centrado y sin deslizar; si no, aborta (arriba la camara ve mas) y
                        # se planea de nuevo con la fase, que se sigue midiendo
                        h_ref = a.h_commit
                        v_rel_xy = math.hypot(vp[0] - v[0], vp[1] - v[1])
                        if e_xy <= a.commit_tol_xy and v_rel_xy <= a.commit_tol_vxy:
                            fase = "compromiso"
                            t_espera_sync = t - wait_since if wait_since is not None else 0.0
                            wait_since = None
                            bajando_plan, plan_tc = False, None
                            fase_ini_comp = self.fase_est.fase(t) if self.fase_est.listo() else math.nan
                            print(f"[{t - t0:6.2f} s] -> compromiso (h_est {h_est * 100:.1f} cm, "
                                  f"vz plataforma {vp[2]:+.2f} m/s, fase estimada {fase_ini_comp:.0f} "
                                  f"grados; {motivo_sync}; espera {t_espera_sync:.1f} s)")
                        else:
                            fase = "alinear"
                            n_aborts += 1
                            aligned_since = None
                            wait_since = None
                            bajando_plan, plan_tc = False, None
                            print(f"[{t - t0:6.2f} s] ABORTO (sin ventana X-Y a h_commit: e_xy "
                                  f"{e_xy * 100:.1f} cm, v_rel_xy {v_rel_xy:.2f} m/s) -> alinear")
                    elif h_ref <= a.h_commit:
                        h_ref = a.h_commit
                        h_dot = 0.0
                        listo, motivo_sync = True, ""
                        if wait_since is None:
                            wait_since = t
                            t_xy_malo = None
                            if a.sync:
                                self.cresta.empezar(t, pp[2])
                        if a.sync:
                            # sincroniza con la oscilacion sin usar la frecuencia (SincroContacto)
                            listo, motivo_sync = self.cresta.listo(t, pp[2], vp[2])
                            # opcional (--sync-tol-h): no empezar el compromiso si el error de altura
                            # es grande; se espera la siguiente ventana, salvo tras 1.5 x --sync-max.
                            # Desactivado por defecto: a 0.5 Hz rechaza justo la ventana buena
                            e_h = h_est - h_ref
                            if listo and a.sync_tol_h is not None and abs(e_h) > a.sync_tol_h and \
                                    t - wait_since < 1.5 * a.sync_max:
                                listo = False
                                n_sync_rechazos += 1
                                if n_sync_rechazos == 1 or n_sync_rechazos % 25 == 0:
                                    print(f"[{t - t0:6.2f} s] sincronia lista pero h - h_ref = "
                                          f"{e_h * 100:+.0f} cm: espero la siguiente ventana")
                        if listo and not centrado:
                            listo = False          # descentrado: se espera la siguiente ventana
                            n_descentrado += 1
                        # X-Y (8 nov 2026): el compromiso no aborta y sus ultimos cm son a ciegas
                        # (la camara pierde el pad cerca del contacto), asi que solo empieza con el
                        # dron centrado y sin deslizar respecto al pad (y, con --commit-t-estable,
                        # con la plataforma sin maniobrar). Si no se cumple en --t-espera-xy s,
                        # aborta y vuelve a alinear (arriba la camara ve mas)
                        v_rel_xy = math.hypot(vp[0] - v[0], vp[1] - v[1])
                        estable = t - t_maniobra >= a.commit_t_estable
                        xy_ok = e_xy <= a.commit_tol_xy and v_rel_xy <= a.commit_tol_vxy and estable
                        if xy_ok:
                            t_xy_malo = None
                        elif t_xy_malo is None:
                            t_xy_malo = t
                        if t_xy_malo is not None and t - t_xy_malo > a.t_espera_xy:
                            fase = "alinear"
                            n_aborts += 1
                            aligned_since = None
                            wait_since = None
                            t_xy_malo = None
                            listo = False
                            print(f"[{t - t0:6.2f} s] ABORTO (sin ventana X-Y en {a.t_espera_xy:.1f} s: "
                                  f"e_xy {e_xy * 100:.1f} cm, v_rel_xy {v_rel_xy:.2f} m/s) -> alinear")
                        elif listo and not xy_ok:
                            listo = False
                            n_xy_rechazos += 1
                            if n_xy_rechazos == 1 or n_xy_rechazos % 50 == 0:
                                print(f"[{t - t0:6.2f} s] listo para el compromiso pero e_xy "
                                      f"{e_xy * 100:.1f} cm, v_rel_xy {v_rel_xy:.2f} m/s, "
                                      f"plataforma {'estable' if estable else 'maniobrando'}: espero")
                        if listo:
                            fase = "compromiso"
                            if wait_since is not None:
                                t_espera_sync = t - wait_since
                            wait_since = None
                            extra = f", {motivo_sync}, espera {t_espera_sync:.1f} s" if a.sync else ""
                            print(f"[{t - t0:6.2f} s] -> compromiso (h_est {h_est * 100:.1f} cm, "
                                  f"vz plataforma {vp[2]:+.2f} m/s{extra})")
                elif fase == "compromiso" and a.comp_abort_xy > 0 and h_est > a.comp_abort_h and \
                        sin_med < a.t_nivelar and e_xy > a.comp_abort_xy:
                    # 16 nov: arriba de --comp-abort-h, con el pad a la vista, el compromiso
                    # todavia aborta si el dron se descentra (la perturbacion lo desplazaba de 3-5
                    # a 10-14 cm en los ultimos 40 cm y las ganancias no pueden subir: margen de
                    # fase 32 grados). Mas abajo ya no aborta: el pad sale de la imagen
                    fase = "alinear"
                    n_aborts += 1
                    aligned_since = None
                    wait_since = None
                    bajando_plan, plan_tc = False, None
                    t_comp_ini = None
                    print(f"[{t - t0:6.2f} s] ABORTO en el compromiso (e_xy {e_xy * 100:.1f} cm a "
                          f"h {h_est * 100:.0f} cm) -> alinear")
                elif fase == "compromiso":
                    h_dot = -a.v_commit
                    h_ref = max(h_ref + h_dot * dtc, -0.10)
                    # contacto estimado: altura <= 0, o ya no bajamos respecto a la plataforma.
                    # "Atorado" solo cuenta cerca de la superficie y con la referencia ya en el
                    # contacto: antes (h_est < 0.10) se disparaba con el dron en el aire cuando la
                    # plataforma lo alcanzaba (Gazebo 2 nov, 0.5 Hz: desarmo a ~5 cm, -0.81 m/s)
                    v_rel = v[2] - vp[2]
                    if h_est < a.h_atorado and h_ref <= 0.0 and v_rel > -0.05:
                        stall_since = t if stall_since is None else stall_since
                    else:
                        stall_since = None
                    t_comp_ini = t if t_comp_ini is None else t_comp_ini
                    # respaldo: el compromiso no dura mas que su bajada nominal + --t-comp-extra;
                    # despues el dron lleva segundos empujando contra la plataforma
                    por_tiempo = t - t_comp_ini > a.h_commit / a.v_commit + a.t_comp_extra
                    contacto = h_est <= a.h_contacto or \
                        (stall_since is not None and t - stall_since >= 0.2) or \
                        (not a.solo_observar and not veh.armado) or por_tiempo
                    if por_tiempo:
                        print(f"[{t - t0:6.2f} s] contacto por tiempo en el compromiso "
                              f"({t - t_comp_ini:.1f} s; h_est {h_est * 100:+.1f} cm)")
                    if contacto:
                        res = "aterrizo"
                        t_td = t
                        td = dict(e_xy=e_xy, v_rel=v_rel, h_est=h_est,
                                  fase_plat=self._fase_plataforma())
                        print(f"[{t - t0:6.2f} s] CONTACTO (estimado): e_xy {e_xy * 100:.1f} cm, "
                              f"v_rel {v_rel:+.2f} m/s, h_est {h_est * 100:+.1f} cm")
                        if not a.solo_observar:
                            if self.al_tocar == "desarmar":
                                for _ in range(3):
                                    veh.desarmar_forzado()
                            elif self.al_tocar == "land":
                                veh.modo_land()
                            else:
                                contacto_piloto = True
                        break

                # ---------- PD + feedforward ----------
                # referencia de la plataforma adelantada --adelanto s (compensa el retraso
                # del vehiculo; 0 = como el simulador)
                ppL, vpL, apL = self.kf.adelantado(a.adelanto)
                if self.adelanto_z != a.adelanto:   # prediccion propia en Z
                    ppZ, vpZ, apZ = self.kf.adelantado(self.adelanto_z)
                    ppL, vpL, apL = ppL.copy(), vpL.copy(), apL.copy()
                    ppL[2], vpL[2], apL[2] = ppZ[2], vpZ[2], apZ[2]
                ref = ppL + np.array([0.0, 0.0, h_ref])
                if not a.sin_ff:
                    v_ref = vpL * np.array([1.0, 1.0, self.k_ff_vel]) + np.array([0.0, 0.0, h_dot])
                    # con 'ca' la aceleracion estimada es casi solo ruido (ver README, 7):
                    # por defecto el FF de aceleracion vale 0 y queda el de velocidad
                    # X-Y: aceleracion de la plataforma (con 'rel' incluye las perturbaciones:
                    # arrastre, viento, sesgo de nivel; funciona como accion integral)
                    a_ff = apL * np.array([self.k_ff_acc_xy, self.k_ff_acc_xy, self.k_ff_acc])
                else:
                    v_ref = np.array([0.0, 0.0, h_dot])
                    a_ff = np.zeros(3)
                if self.relativo:       # el termino D usa la velocidad relativa del pad
                    v_ref[:2] = vpL[:2]
                a_cmd = Kp * (ref - p) + Kd * (v_ref - v) + a_ff
                if self.ki_xy > 0:
                    # integral: solo con el pad a la vista, cerca del centro y antes del
                    # compromiso; fuera de eso se conserva el valor (no se borra)
                    exy = (ref - p)[:2]
                    if sin_med < a.t_nivelar and fase != "compromiso" and \
                            float(np.hypot(*exy)) < a.i_zona_xy:
                        int_xy = sat_vec(int_xy + self.ki_xy * exy * dtc, a.i_max_xy)
                    a_cmd[:2] += int_xy
                a_cmd[:2] = sat_vec(a_cmd[:2], a.a_max_xy)
                a_cmd[2] = min(max(a_cmd[2], -a.a_max_down), a.a_max_up)
                # cascada: P de posicion -> velocidad; el lazo de velocidad de ArduPilot
                # (400 Hz, sin el retardo de MAVLink) aporta el amortiguamiento (termino Kd)
                v_cmd = v_ref + Kpos * (ref - p)
                v_cmd[:2] = sat_vec(v_cmd[:2], a.v_max_xy)
                v_cmd[2] = min(max(v_cmd[2], -a.v_max_z), a.v_max_z)

                # ---------- limite de seguridad: velocidad de acercamiento ----------
                # El dron no se acerca a la plataforma (en vertical) mas rapido de
                # v_lim(h) = (h - h_min) / T: lo que puede frenar con su retraso. En el
                # compromiso se permite al menos --seg-v-contacto para poder aterrizar;
                # fuera de el, bajo h_min obliga a alejarse. Corrige el comando, no el
                # estado: con retraso grande el dron puede pasarse un poco.
                seg = 0
                if not a.sin_limite:
                    v_lim = (h_est - a.seg_h_min) / a.seg_t
                    v_lim = max(v_lim, a.seg_v_contacto) if fase == "compromiso" else \
                        max(v_lim, -a.seg_v_alejar)
                    v_min_cmd = vp[2] - v_lim
                    if v_cmd[2] < v_min_cmd:
                        v_cmd[2] = min(v_min_cmd, a.v_max_z)
                        a_ff[2] = max(a_ff[2], 0.0)
                        a_cmd[2] = max(a_cmd[2], Kd[2] * (v_cmd[2] - v[2]))
                        seg = 1
                        n_seg += 1

                # sin pad > --t-nivelar (fuera del compromiso): no acercarse a la plataforma y,
                # por debajo de --h-hover (o de --h-devolver-min con devolver), subir para
                # recuperar el pad en la imagen o devolver el control a una altura segura.
                #  - con --al-perder-pad buscar, hasta --t-seguir-sin-pad s mas (8 nov 2026,
                #    plataforma que se traslada): sigue la prediccion X-Y con la velocidad
                #    acotada a --v-max-plat (si se nivela, la plataforma se aleja);
                #  - despues (o con devolver): no seguir la prediccion X-Y (velocidad estimada a
                #    0, mantener la posicion o nivelarse con el trim aprendido), como el 3 nov.
                sin_pad_total = sin_med > a.t_nivelar and fase != "compromiso"
                devolver = self.al_perder == "devolver"
                siguiendo = sin_pad_total and not devolver and \
                    sin_med <= a.t_nivelar + a.t_seguir_sin_pad
                sin_pad = sin_pad_total and not siguiendo
                if sin_med < 0.15 and self.est_xy == "rel":
                    # trim aprendido por el estimador rel (aceleracion de la plataforma +
                    # perturbaciones), promediado 2 s; frenar_xy() lo borra al perder el pad
                    trim_ap += (np.clip(apL[:2], -a.a_max_plat_xy, a.a_max_plat_xy) *
                                self.k_ff_acc_xy - trim_ap) * min(1.0, dtc / 2.0)
                vz_esp = 0.0
                if sin_pad_total:
                    # solo se aleja si la plataforma (estimada) se le viene encima
                    vz_esp = 0.0 if a.sin_limite else \
                        max(0.0, vp[2] - max((h_est - a.seg_h_min) / a.seg_t, -a.seg_v_alejar))
                    # cerca de la plataforma sube a una altura segura antes de devolver el
                    # control (con la plataforma oscilando, ALT_HOLD a 20 cm no es seguro)
                    h_sube = (max(a.h_devolver_min, a.h_hover + 0.4) if a.t_recuperar > 0
                              else a.h_devolver_min) if devolver else a.h_hover
                    if h_est < h_sube:
                        vz_esp = max(vz_esp, a.v_subir_sin_pad)
                    vz_esp = min(vz_esp, a.v_max_z)
                if siguiendo:
                    self.kf.limitar_v_xy(a.v_max_plat)
                    if not self.actitud:
                        v_cmd[2] = vz_esp
                if sin_pad:
                    self.kf.frenar_xy()
                    if not self.actitud:
                        v_cmd[0] = v_cmd[1] = 0.0
                        a_ff[:] = 0.0
                        v_cmd[2] = vz_esp

                if self.actitud:
                    # aceleracion horizontal (marco nivelado, N-E) -> cabeceo y alabeo en el
                    # marco del dron, como el control del dron real: pitch = -atan(a_adelante / g)
                    yaw_a = float(att[2])
                    cy, sy = math.cos(yaw_a), math.sin(yaw_a)
                    # sin pad > --t-nivelar (fuera del compromiso): sin fuente de posicion, seguir
                    # la prediccion seria volar a ciegas -> altura constante y "nivelado" con el
                    # trim aprendido por la integral (con 0 grados exactos el F450 deriva: su
                    # sesgo medido, ~0.06 m/s^2 por eje, lo aleja 1 m en ~5 s)
                    a_xy = (int_xy + trim_ap) if sin_pad else a_cmd[:2]
                    a_ad = cy * a_xy[0] + sy * a_xy[1]
                    a_de = -sy * a_xy[0] + cy * a_xy[1]
                    lim = math.radians(a.ang_max)
                    pitch_c = min(max(-math.atan(a_ad / G), -lim), lim)
                    roll_c = min(max(math.atan(a_de * math.cos(pitch_c) / G), -lim), lim)
                    # que el pad no se salga de la imagen por la propia inclinacion (10 nov; fuera
                    # del compromiso y con el ID 1 de cuerpo entero en la imagen)
                    if a.limite_campo and fase in ("alinear", "descenso") and h_est > 0.35 \
                            and sin_med < a.t_nivelar:
                        rel_ned = np.array([pp[0] - p[0], pp[1] - p[1], p[2] + self.alt_patas - pp[2]])
                        roll_c, pitch_c = self._limitar_por_campo(roll_c, pitch_c, att, rel_ned)
                    cmd_act = (roll_c, pitch_c, self._empuje(v_cmd[2]))
                    if sin_pad or siguiendo:    # respetando el limite de acercamiento
                        cmd_act = (roll_c, pitch_c, self._empuje(vz_esp))

                if not a.solo_observar:
                    if not veh.armado or veh.modo != self.modo_esperado:
                        print(f"[{t - t0:6.2f} s] El dron salio de {NOMBRE_MODO[self.modo_esperado]} "
                              "o se desarmo: intento cancelado (el piloto tiene el control).")
                        res = "cancelado"
                        break
                    if self.actitud:
                        veh.enviar_actitud(cmd_act[0], cmd_act[1], yaw0, cmd_act[2])
                    elif a.salida == "velacc":
                        veh.enviar_velacc([v_cmd[0], v_cmd[1], -v_cmd[2]],
                                          [a_ff[0], a_ff[1], -a_ff[2]], yaw0)
                    elif a.salida == "accel":
                        veh.enviar_accel([a_cmd[0], a_cmd[1], -a_cmd[2]], yaw0)
                    else:
                        veh.enviar_pva([ref[0], ref[1], -(ref[2] + self.alt_patas)],
                                       [v_ref[0], v_ref[1], -v_ref[2]],
                                       [a_ff[0], a_ff[1], -a_ff[2]], yaw0)

                if fase in ("descenso", "compromiso") and h_ref > 0.0:
                    sum_eh2 += (h_est - h_ref) ** 2
                    n_eh += 1
                if math.hypot(ap[0], ap[1]) > a.commit_tol_axy:
                    t_maniobra = t

                # verdad (Gazebo o mundo sintetico): SOLO para el log y las metricas
                gt = ent.verdad()
                gtd = gt["dron"] if gt and gt["dron"] is not None else [math.nan] * 3
                gtz = (a.z_plat + gt["plat_z"]) if gt else math.nan
                gtv = gt["plat_vz"] if gt else math.nan
                gt_px = a.plat_xy[0] + gt.get("plat_x", 0.0) if gt else math.nan
                gt_py = a.plat_xy[1] + gt.get("plat_y", 0.0) if gt else math.nan
                gt_exy = math.hypot(gtd[0] - gt_px, gtd[1] - gt_py)
                if fase in ("descenso", "compromiso"):
                    sum_exy2 += e_xy * e_xy
                    n_exy += 1
                    if math.isfinite(gt_exy):
                        sum_exy2_gt += gt_exy * gt_exy
                        n_exy_gt += 1
                ad = self.kf.u if self.est_xy == "rel" else self._a_dron(t)
                if ad is None:
                    ad = [math.nan, math.nan]
                log.writerow([f"{t:.4f}", fase, self.ult_id, f"{self.ult_hcam:.3f}",
                              *[f"{x:.4f}" for x in p], *[f"{x:.4f}" for x in v],
                              *[f"{x:.4f}" for x in pp], f"{vp[2]:.4f}", f"{ap[2]:.4f}",
                              f"{self.kf.c:.4f}", f"{h_est:.4f}", f"{h_ref:.4f}", f"{e_xy:.4f}",
                              *[f"{x:.3f}" for x in a_cmd], *[f"{x:.4f}" for x in att],
                              f"{gtz:.4f}", f"{gtv:.4f}", *[f"{x:.4f}" for x in gtd],
                              f"{gtd[2] - self.alt_patas - gtz:.4f}",
                              *[f"{x:.3f}" for x in v_cmd], f"{edad_tel:.3f}",
                              f"{time.time():.3f}", seg, f"{math.degrees(cmd_act[0]):.2f}",
                              f"{math.degrees(cmd_act[1]):.2f}", f"{cmd_act[2]:.3f}",
                              f"{mon_dif:.3f}", f"{mon_vib:.1f}", f"{mon_vplat:.3f}",
                              f"{int_xy[0]:.4f}", f"{int_xy[1]:.4f}",
                              f"{vp[0]:.4f}", f"{vp[1]:.4f}", f"{ap[0]:.4f}", f"{ap[1]:.4f}",
                              f"{ad[0]:.4f}", f"{ad[1]:.4f}", f"{gt_px:.4f}", f"{gt_py:.4f}",
                              f"{gt_exy:.4f}"])
                # contacto real (verdad de Gazebo) para las metricas
                if verdad_td is None and gt and gt["dron"] is not None:
                    pies = gt["dron"][2] - self.alt_patas
                    if pies - gtz <= 0.015:
                        verdad_td = self._verdad_contacto(gt, t, v[2])

                if sin_med > a.t_perdido and not perdido_avisado and fase != "compromiso":
                    print(f"[{t - t0:6.2f} s] (sin deteccion hace {sin_med:.2f} s)")
                    perdido_avisado = True
                elif sin_med < a.t_perdido:
                    perdido_avisado = False

                if t - t0 > a.t_max:
                    res = "tiempo"
                    break
                if t - t_rep >= 1.0:
                    print(f"[{t - t0:6.2f} s] {fase:10s} ID{self.ult_id} h_est {h_est:5.2f} "
                          f"h_ref {h_ref:5.2f} e_xy {e_xy * 100:4.1f} cm  plat z {pp[2]:+.3f} "
                          f"vz {vp[2]:+.2f}  med {n_med_rep / (t - t_rep):4.1f} Hz  "
                          f"a [{a_cmd[0]:+.1f} {a_cmd[1]:+.1f} {a_cmd[2]:+.1f}]")
                    t_rep, n_med_rep = t, 0
        except KeyboardInterrupt:
            print("\nInterrumpido por el usuario.")
            self._mantener()
            res = res or "interrumpido"
        finally:
            # seguir registrando 1.5 s simulados para capturar el contacto real
            if res == "aterrizo":
                t_fin = ent.t_sim() + 1.5
                t_env = 0.0
                while ent.t_sim() < t_fin and (verdad_td is None or contacto_piloto):
                    if contacto_piloto and time.time() - t_env > 0.05:
                        veh.enviar_actitud(0.0, 0.0, yaw0, 0.0)    # nivelado, bajando a fondo
                        t_env = time.time()
                    gt = ent.verdad()
                    if verdad_td is None and gt and gt["dron"] is not None:
                        if gt["dron"][2] - self.alt_patas - (a.z_plat + gt["plat_z"]) <= 0.015:
                            _, vel, _ = veh.estado(ent.t_sim())
                            verdad_td = self._verdad_contacto(gt, ent.t_sim(), -vel[2])
                    time.sleep(0.002)
            flog.close()
        if res == "devuelto" or (res in ("tiempo", "altura_inconsistente") and
                                 self.al_perder == "devolver"):
            self._devolver({"devuelto": "Pad perdido", "tiempo": "Tiempo agotado"}.get(
                res, "Altura del EKF no creible"))
        elif res in ("pad_perdido", "tiempo", "altura_inconsistente"):
            self._mantener()

        t_end = ent.t_sim()
        dur = (t_td if res == "aterrizo" else t_end) - t0
        rms = math.sqrt(sum_eh2 / n_eh) if n_eh else math.nan
        tasa = (self.n_med - n_med0) / max(t_end - t0, 1e-6)
        print("\n================ RESUMEN ================")
        print(f"Resultado:            {res}")
        print(f"Tiempo de aterrizaje: {dur:6.1f} s simulados   (criterio <= 90 s)")
        print(f"Abortos:              {n_aborts}")
        if not a.sin_limite:
            print(f"Limite de acercamiento activo: {n_seg} ciclos ({n_seg / a.rate:.1f} s)")
        if self.actitud:
            print(f"Limite de inclinacion por campo de vision: {self.n_limite_campo} ciclos "
                  f"({self.n_limite_campo / a.rate:.1f} s)")
        print(f"Detecciones del pad:  {tasa:5.1f} Hz (s simulado)  ID1 {self.stats['id1']}, "
              f"ID2 {self.stats['id2']}, imagenes {self.stats['imagenes']}")
        if self.stats["descartadas"]:
            print(f"Detecciones descartadas a proposito (--perdida-det): {self.stats['descartadas']}")
        if self.stats["sin_tel"]:
            print(f"Detecciones sin telemetria de su instante (extrapoladas): "
                  f"{self.stats['sin_tel']}")
        if self.edades_img:
            ed = np.array(self.edades_img)
            print(f"Edad de las imagenes al procesarlas: mediana {np.median(ed) * 1000:.0f} ms, "
                  f"p95 {np.percentile(ed, 95) * 1000:.0f} ms"
                  + ("   <-- ATRASO: resultado no confiable (README 11.2)"
                     if np.percentile(ed, 95) > 0.15 else ""))
        print(f"RMS error de altura en el descenso: {rms * 100:5.1f} cm")
        rms_xy = math.sqrt(sum_exy2 / n_exy) if n_exy else math.nan
        rms_xy_gt = math.sqrt(sum_exy2_gt / n_exy_gt) if n_exy_gt else math.nan
        print(f"RMS e_xy en descenso y compromiso: {rms_xy * 100:5.1f} cm estimado"
              + (f", {rms_xy_gt * 100:5.1f} cm real" if math.isfinite(rms_xy_gt) else "")
              + f"   (estimador X-Y {self.est_xy}, reinicios {self.stats['reinicios_xy']}, "
              f"esperas por X-Y {n_xy_rechazos / a.rate:.1f} s)")
        if a.sync and math.isfinite(t_espera_sync):
            print(f"Espera de sincronia:  {t_espera_sync:5.1f} s ({motivo_sync})")
        if self.sync_fase:
            P = self.fase_est.periodo()
            print(f"Periodo estimado en linea: {P:.2f} s" if P else "Periodo estimado en linea: -"
                  + (f"; fase al empezar el compromiso {fase_ini_comp:.0f} grados"
                     if math.isfinite(fase_ini_comp) else ""))
        fila = dict(fecha=time.strftime("%Y-%m-%d %H:%M:%S"), resultado=res, modo=modo,
                    estimador=a.estimador, sync=int(a.sync), etiqueta=a.etiqueta,
                    estimador_xy=self.est_xy, rms_xy=round(rms_xy, 4),
                    rms_xy_real=("" if not math.isfinite(rms_xy_gt) else round(rms_xy_gt, 4)),
                    freq=(a.freq if a.estimador == "armonico" else ""),
                    t_aterrizaje=round(dur, 2), abortos=n_aborts,
                    tasa_det=round(tasa, 1), rms_h=round(rms, 4),
                    t_espera_sync=("" if not math.isfinite(t_espera_sync)
                                   else round(t_espera_sync, 2)))
        if res == "aterrizo":
            print(f"Estimado al contacto: e_xy {td['e_xy'] * 100:5.1f} cm, "
                  f"v_rel {td['v_rel']:+.2f} m/s")
            fila.update(e_xy_est=round(td["e_xy"], 4), v_rel_est=round(td["v_rel"], 3))
        if verdad_td:
            ok = verdad_td["e_xy"] <= 0.10
            print(f"Verdad (Gazebo):      e_xy {verdad_td['e_xy'] * 100:5.1f} cm "
                  f"[{'OK' if ok else 'NO'} <= 10 cm, {'OK' if verdad_td['e_xy'] <= 0.05 else 'NO'}"
                  f" <= 5 cm], v_rel {verdad_td['v_rel']:+.2f} m/s "
                  f"[{'OK' if abs(verdad_td['v_rel']) <= 0.6 else 'NO'} <= 0.6], "
                  f"vz plataforma {verdad_td['vz_plat']:+.2f} m/s")
            vxy = verdad_td.get("v_rel_xy", math.nan)
            print(f"                      v_rel lateral {vxy:.2f} m/s, plataforma a "
                  f"{verdad_td.get('v_plat_xy', math.nan):.2f} m/s en X-Y")
            fila.update(e_xy_real=round(verdad_td["e_xy"], 4), v_rel_real=round(verdad_td["v_rel"], 3),
                        vz_plat_real=round(verdad_td["vz_plat"], 3),
                        v_rel_xy_real=("" if not math.isfinite(vxy) else round(vxy, 3)),
                        v_plat_xy_real=round(verdad_td.get("v_plat_xy", math.nan), 3))
        elif res == "aterrizo":
            print("Verdad (Gazebo):      no disponible (sin /dynamic_pose/info o /plataforma/joint_state)")
        print(f"Log: {ruta_log}")
        fila.update(seg_s=round(n_seg / a.rate, 2), salida=a.salida, log=os.path.basename(ruta_log))
        agregar_resumen(os.path.join(a.logdir, "resumen.csv"), fila)
        if contacto_piloto:
            self._sostener_contacto(yaw0)
        return fila

    def _verdad_contacto(self, gt, t, vz_dron):
        """Metricas del contacto real (Gazebo / mundo sintetico). La plataforma esta en
        --plat-xy + (mov_x, mov_y); la velocidad lateral relativa sale de la pose del dron."""
        a = self.a
        px = a.plat_xy[0] + gt.get("plat_x", 0.0)
        py = a.plat_xy[1] + gt.get("plat_y", 0.0)
        pvx, pvy = gt.get("plat_vx", 0.0), gt.get("plat_vy", 0.0)
        dv = gt.get("dron_v")
        v_rel_xy = math.nan if dv is None else math.hypot(dv[0] - pvx, dv[1] - pvy)
        return dict(t=t, e_xy=math.hypot(gt["dron"][0] - px, gt["dron"][1] - py),
                    v_rel=vz_dron - gt["plat_vz"], vz_plat=gt["plat_vz"],
                    v_rel_xy=v_rel_xy, v_plat_xy=math.hypot(pvx, pvy))

    def _sostener_contacto(self, yaw):
        """--al-tocar piloto: el script no desarma. Mantiene el dron nivelado y bajando a
        fondo (empuje 0 = tasa de descenso maxima) hasta que el piloto lo desarme o cambie
        de modo desde el radio, o Ctrl+C."""
        veh = self.veh
        print("CONTACTO: el dron queda nivelado y empujando hacia abajo. DESARMA DESDE EL RADIO.")
        t_aviso = time.time()
        try:
            while veh.armado and veh.modo == self.modo_esperado:
                veh.enviar_actitud(0.0, 0.0, yaw, 0.0)
                if time.time() - t_aviso > 2.0:
                    print("  ... esperando desarme o cambio de modo desde el radio")
                    t_aviso = time.time()
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("Interrumpido: dejo de mandar comandos (ArduPilot aplica GUID_TIMEOUT).")
        print("Desarmado o fuera de GUIDED_NOGPS: el script termina.")

    def _fase_plataforma(self):
        """Fase estimada de la oscilacion [rad] (0 = cruzando la media hacia arriba)."""
        k = self.kf.ax[2]
        if k.model != 'harmonic':
            return math.nan
        w = max(k.w, 1e-6)
        return math.atan2(k.x[0] - k.x[2], k.x[1] / w) % (2 * math.pi)


CAMPOS_RESUMEN = ["fecha", "resultado", "modo", "estimador", "sync", "etiqueta", "freq",
                  "t_aterrizaje", "abortos", "tasa_det", "rms_h", "t_espera_sync",
                  "e_xy_est", "v_rel_est", "e_xy_real", "v_rel_real", "vz_plat_real",
                  "salida", "seg_s",
                  # 8 nov 2026: plataforma que se traslada en X-Y
                  "estimador_xy", "rms_xy", "rms_xy_real", "v_rel_xy_real", "v_plat_xy_real",
                  "log"]


def agregar_resumen(ruta, fila):
    """Agrega una fila a resumen.csv. Si el archivo es de una version anterior
    (otras columnas), lo reescribe con las columnas nuevas sin perder filas."""
    filas, reescribir = [], not os.path.exists(ruta)
    if not reescribir:
        with open(ruta, newline="") as f:
            r = csv.DictReader(f)
            if r.fieldnames != CAMPOS_RESUMEN:
                filas, reescribir = list(r), True
    if reescribir:
        with open(ruta, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=CAMPOS_RESUMEN, extrasaction="ignore")
            w.writeheader()
            for x in filas:
                if not x.get("estimador"):
                    x["estimador"] = "armonico"      # todas las versiones anteriores
                w.writerow(x)
    with open(ruta, "a", newline="") as f:
        csv.DictWriter(f, fieldnames=CAMPOS_RESUMEN, extrasaction="ignore").writerow(fila)


def argumentos(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_argument_group("conexiones")
    g.add_argument("--mav", default="tcp:127.0.0.1:5762",
                   help="MAVLink de SITL (5762 = SERIAL1, independiente de MAVProxy)")
    g.add_argument("--world", default="plataforma_oscilatoria")
    g.add_argument("--topic", default="/downcam/image")
    g.add_argument("--baud", type=int, default=921600, help="baudios si --mav es un puerto serie")
    g.add_argument("--fuente-z", choices=["auto", "local", "vz", "global", "vfr"], default="auto",
                   help="de donde sale la altura del dron (auto: LOCAL_POSITION_NED, si no la "
                        "integral de la vz de GLOBAL_POSITION_INT, si no relative_alt, si no "
                        "VFR_HUD). 'vz' es la del dron real sin GPS (barometro con deriva)")
    g.add_argument("--ruido-f450", action="store_true",
                   help="solo simulacion: agrega a la altura y la vz de SITL el ruido medido en el "
                        "F450 sin GPS (relative_alt sd 12 cm con deriva, vz sd 1.2 cm/s)")
    g.add_argument("--espera-tel", type=float, default=0.4,
                   help="s maximos que la parte vertical de una deteccion espera la "
                        "telemetria de su instante (0 = no esperar)")
    g.add_argument("--retraso-f450", action="store_true",
                   help="solo simulacion: retiene la telemetria como MAVProxy por UART en el "
                        "F450 (mediana 4 ms, p95 ~170 ms, maximo 300 ms)")
    g.add_argument("--tasa-min", type=float, default=None,
                   help="Hz minimos de la telemetria para mandar comandos (real: 20)")
    g.add_argument("--modelo", choices=("iris", "f450"), default="iris",
                   help="solo simulacion: modelo de Gazebo. f450 = mundo plataforma_f450.sdf "
                        "(models/f450_downcam): convierte la imagen a la de la camara real, con "
                        "su distorsion y su montaje")
    g.add_argument("--perturbacion-f450", action="store_true",
                   help="solo simulacion, salida actitud: perturbacion horizontal medida en el "
                        "F450 (sesgo de 0.064 m/s^2 por eje y aleatoria de 0.10 m/s^2), sumada a "
                        "la actitud que se manda")
    g.add_argument("--perdida-det", type=float, default=0.0,
                   help="solo simulacion: fraccion de detecciones del pad que se descartan, en "
                        "rafagas (F450 con el pad en la imagen: 0.05; prueba dura: 0.5)")
    g.add_argument("--semilla", type=int, default=None,
                   help="semilla del ruido, retraso, perdidas y perturbacion inyectados "
                        "(comparaciones pareadas; por defecto, aleatoria)")
    g.add_argument("--rafaga-det", type=float, default=2.2,
                   help="largo medio de una rafaga de --perdida-det [cuadros] (F450: 2.2)")
    g.add_argument("--perdida-f450", action="store_true",
                   help="solo simulacion: --perdida-det 0.05 --rafaga-det 2.2 (vuelos 10-11 nov)")
    g = ap.add_argument_group("monitor de altura (vibracion / EKF; ver MonitorAltura)")
    g.add_argument("--sin-monitor", action="store_true",
                   help="no revisar que la altura del EKF sea creible")
    g.add_argument("--mon-dif", type=float, default=2.0,
                   help="subida del EKF - subida del barometro [m/s] sostenida 0.5 s")
    g.add_argument("--mon-clip", type=float, default=20,
                   help="clipping del acelerometro en 5 s")
    g.add_argument("--mon-var", type=float, default=0.5,
                   help="pos_vert_variance del EKF")
    g.add_argument("--mon-vib", type=float, default=30.0,
                   help="vibracion Z media en 1 s [m/s^2] (aviso en vuelo; no toma el control)")
    g.add_argument("--mon-vplat", type=float, default=1.0,
                   help="velocidad aparente de la plataforma [m/s] sostenida 0.3 s (camara)")
    g = ap.add_argument_group("pad y plataforma")
    g.add_argument("--lado-grande", type=float, default=0.18, help="lado del ID 1 [m]")
    g.add_argument("--lado-chico", type=float, default=0.02, help="lado del ID 2 [m]")
    g.add_argument("--preferir", choices=["grande", "chico"], default="grande",
                   help="marcador que se usa si se ven los dos")
    g.add_argument("--estimador", choices=["armonico", "ca", "auto"], default="auto",
                   help="modelo del eje Z de la plataforma. auto (por defecto desde el 17 nov): ca "
                        "hasta medir el periodo en linea y despues armonico con ese periodo; no usa "
                        "la frecuencia. armonico: necesita --freq (frecuencia conocida). ca: "
                        "aceleracion constante")
    g.add_argument("--freq", type=float, default=0.3,
                   help="frecuencia de la plataforma [Hz] para el estimador armonico "
                        "(la misma de oscilar_plataforma.py; 0 = quieta). Se ignora con --estimador ca")
    g.add_argument("--z-plat", type=float, default=0.45, help="altura media de la superficie [m] (metricas)")
    g.add_argument("--plat-xy", type=float, nargs=2, default=[0.0, 0.0],
                   help="centro del pad en el mundo de Gazebo [m] (metricas)")
    g = ap.add_argument_group("controlador (valores del simulador en Python)")
    g.add_argument("--rate", type=float, default=50.0)
    g.add_argument("--salida", choices=["velacc", "accel", "pva", "actitud"], default="velacc",
                   help="velacc (por defecto): v = v_ref + (wn/2zeta)(ref - p) y a = a_ff; el lazo de "
                        "velocidad de ArduPilot hace de termino derivativo. accel: a_cmd del PD+FF "
                        "(como el simulador; sensible al retardo). pva: referencia pos/vel/acel. "
                        "actitud: SET_ATTITUDE_TARGET en GUIDED_NOGPS (dron real sin GPS): cabeceo y "
                        "alabeo del PD+FF horizontal relativo al pad, empuje = tasa de ascenso")
    g.add_argument("--relativo", action="store_true",
                   help="control X-Y relativo al pad aunque haya posicion (implicito con actitud)")
    g.add_argument("--ang-max", type=float, default=8.0,
                   help="salida actitud: angulo maximo de cabeceo/alabeo [grados]")
    g.add_argument("--v-sube", type=float, default=None,
                   help="salida actitud: WP_SPD_UP [m/s] (por defecto se lee del autopiloto)")
    g.add_argument("--v-baja", type=float, default=None,
                   help="salida actitud: WP_SPD_DN [m/s] (por defecto se lee del autopiloto)")
    g.add_argument("--adelanto-z", type=float, default=None,
                   help="prediccion de la plataforma en Z [s] (por defecto 0.25 con actitud, que no "
                        "puede mandar el feedforward de aceleracion; si no, igual a --adelanto)")
    g.add_argument("--adelanto", type=float, default=0.0,
                   help="s de prediccion de la plataforma en la referencia (compensa el retraso)")
    g.add_argument("--v-max-xy", type=float, default=1.0)
    g.add_argument("--v-max-z", type=float, default=1.0)
    g.add_argument("--wn-xy", type=float, default=None,
                   help="frecuencia natural del PD horizontal (por defecto 2.0; 1.0 con actitud)")
    g.add_argument("--zeta-xy", type=float, default=None,
                   help="amortiguamiento horizontal (por defecto 0.9)")
    g.add_argument("--ki-xy", type=float, default=None,
                   help="ganancia integral horizontal [1/s^3] (por defecto 0.3 con actitud, 0 en "
                        "las otras salidas; 0 = sin integral)")
    g.add_argument("--i-max-xy", type=float, default=0.3,
                   help="limite del termino integral [m/s^2] (0.3 = 1.75 grados de trim)")
    g.add_argument("--i-zona-xy", type=float, default=0.3,
                   help="la integral solo acumula con el pad a menos de esto del centro [m]")
    g.add_argument("--wn-z", type=float, default=2.2)
    g.add_argument("--zeta-z", type=float, default=0.9)
    g.add_argument("--a-max-xy", type=float, default=3.0)
    g.add_argument("--a-max-up", type=float, default=4.0)
    g.add_argument("--a-max-down", type=float, default=3.0)
    g.add_argument("--h-hover", type=float, default=0.80)
    g.add_argument("--align-tol", type=float, default=None,
                   help="error X-Y para empezar a bajar [m] (0.05; 0.08 con actitud)")
    g.add_argument("--align-time", type=float, default=None,
                   help="tiempo dentro de --align-tol [s] (0.8; 0.5 con actitud)")
    g.add_argument("--k-radio", type=float, default=None,
                   help="en el descenso solo se baja con e_xy < min(--abort-tol, max(0.04, k * "
                        "altura)); si no, se mantiene la altura (no aborta). Tambien condiciona el "
                        "compromiso. 0 = desactivado (por defecto 0.25 con actitud, 0 en las otras; "
                        "0.25 es la regla de aterrizar.py, probada en vuelo el 12 nov)")
    g.add_argument("--v-descend", type=float, default=0.25)
    g.add_argument("--h-commit", type=float, default=None,
                   help="altura sobre la plataforma donde se espera la sincronia y empieza el "
                        "compromiso [m] (0.20; 0.40 con actitud: a 0.20 m el pad sale de la imagen "
                        "con 9 cm de error y el F450 se mueve +-7 cm)")
    g.add_argument("--v-commit", type=float, default=0.35)
    g.add_argument("--abort-tol", type=float, default=0.12,
                   help="e_xy que aborta el descenso por debajo de --abort-tol-h0 [m]")
    g.add_argument("--abort-tol-pend", type=float, default=0.2,
                   help="aumento de la tolerancia de aborto por metro de altura sobre --abort-tol-h0")
    g.add_argument("--abort-tol-h0", type=float, default=0.30)
    g.add_argument("--abort-tol-max", type=float, default=0.20,
                   help="tolerancia de aborto maxima [m] (con la camara del F450 el ID 2 sigue "
                        "visible con ~0.17 m de error a 0.5 m de altura)")
    g.add_argument("--v-climb", type=float, default=0.30)
    g.add_argument("--commit-tol-xy", type=float, default=0.06,
                   help="e_xy maximo para empezar el compromiso [m] (si no, espera a h_commit)")
    g.add_argument("--commit-tol-vxy", type=float, default=0.20,
                   help="velocidad lateral relativa maxima para empezar el compromiso [m/s]")
    g.add_argument("--commit-tol-axy", type=float, default=0.10,
                   help="aceleracion X-Y estimada de la plataforma que cuenta como maniobra [m/s^2]")
    g.add_argument("--commit-t-estable", type=float, default=0.0,
                   help="s sin maniobra de la plataforma para empezar el compromiso (0 = no exigir; "
                        "con vibracion el ruido de la aceleracion estimada la mantiene cerrada)")
    g.add_argument("--t-espera-xy", type=float, default=2.0,
                   help="s esperando a h_commit a que se cumplan las condiciones X-Y del compromiso; "
                        "despues aborta y vuelve a alinear (arriba la camara ve mas)")
    g.add_argument("--comp-abort-xy", type=float, default=0.07,
                   help="e_xy que aborta el compromiso mientras h > --comp-abort-h y se ve el pad [m] "
                        "(0 = el compromiso nunca aborta, como antes del 16 nov)")
    g.add_argument("--comp-abort-h", type=float, default=0.20,
                   help="altura sobre la plataforma por debajo de la cual el compromiso ya no aborta [m]")
    g.add_argument("--abort-h", type=float, default=0.25,
                   help="error de altura |h - h_ref| que aborta el descenso [m]")
    g.add_argument("--sync", action="store_true",
                   help="sincronizar el compromiso con la oscilacion (no usa la frecuencia)")
    g.add_argument("--sync-modo", choices=["subida", "cresta", "fase"], default="fase",
                   help="fase (por defecto desde el 17 nov): esperar a --h-espera y planear la bajada "
                        "con el periodo y la fase medidos en linea para empezar el compromiso en "
                        "--fase-compromiso. subida: empezar el compromiso a h_commit cuando la "
                        "plataforma sube tras un valle. cresta: justo despues de una cresta")
    g.add_argument("--sync-nivel", type=float, default=0.25,
                   help="modo subida: fraccion del pico a pico que debe subir sobre el valle")
    g.add_argument("--sync-ventana", type=float, default=4.0,
                   help="s de historia de la altura de la plataforma para el detector de cresta")
    g.add_argument("--sync-quieta", type=float, default=0.02,
                   help="pico a pico [m] por debajo del cual la plataforma se considera quieta")
    g.add_argument("--sync-delta", type=float, default=0.01,
                   help="histeresis minima [m] para reconocer subida y cresta")
    g.add_argument("--sync-frac", type=float, default=0.10,
                   help="histeresis como fraccion del pico a pico")
    g.add_argument("--sync-tol-h", type=float, default=None,
                   help="|h - h_commit| maximo [m] para empezar el compromiso con --sync "
                        "(por defecto no se exige)")
    g.add_argument("--fase-compromiso", type=float, default=315.0,
                   help="sync-modo fase: fase de la plataforma en la que se planea empezar el "
                        "compromiso [grados] (0 = cruce de la media subiendo, 90 = cresta, 270 = valle)")
    g.add_argument("--fase-ventana", type=float, default=60.0,
                   help="sync-modo fase: se arranca la bajada si la fase de llegada a h_commit queda a "
                        "+- esto del objetivo [grados] y el dron esta centrado; 0 = el instante exacto")
    g.add_argument("--fase-tol-xy", type=float, default=0.08,
                   help="sync-modo fase con ventana: e_xy maximo para arrancar la bajada [m]")
    g.add_argument("--h-espera", type=float, default=0.80,
                   help="sync-modo fase: altura sobre la plataforma donde se espera el instante de "
                        "bajar [m] (arriba el pad esta lejos del borde de la imagen)")
    g.add_argument("--sync-max", type=float, default=15.0,
                   help="s maximos de espera antes de comprometerse sin sincronia")
    g.add_argument("--sin-ff", action="store_true", help="desactivar el feedforward")
    g.add_argument("--k-ff-vel", type=float, default=None,
                   help="ganancia del feedforward de velocidad de la plataforma en Z "
                        "(por defecto 1 con armonico y 0.5 con ca)")
    g.add_argument("--k-ff-acc", type=float, default=None,
                   help="ganancia del feedforward de aceleracion de la plataforma en Z "
                        "(por defecto 1 con armonico y 0 con ca)")
    g.add_argument("--q-harm", type=float, default=0.01)
    g.add_argument("--q-ca", type=float, default=2.0,
                   help="densidad del jerk del estimador ca [m^2/s^5]")
    g.add_argument("--q-xy", type=float, default=None,
                   help="ruido de proceso X-Y del filtro (0.02; 0.5 con actitud o --relativo: el "
                        "movimiento relativo incluye la aceleracion del dron)")
    g.add_argument("--estimador-xy", choices=["rel", "ca", "cv"], default=None,
                   help="modelo X-Y de la plataforma. rel: posicion relativa pad-dron con la "
                        "aceleracion del dron (de su actitud) como entrada; es el de la salida actitud. "
                        "ca: aceleracion constante con la posicion del dron (velacc). cv: velocidad "
                        "constante (hasta el 8 nov). Por defecto rel con actitud/--relativo, si no ca")
    g.add_argument("--r-xy-escala", type=float, default=None,
                   help="escala de la desviacion de la medicion X-Y del pad (0.003 + 0.010 h m). Por "
                        "defecto 2 con la salida actitud y 1 con las demas (Gazebo pareado 1 contra 2: "
                        "8/20 contra 11/20; offline 13/36 contra 32/36: README 15.2)")
    g.add_argument("--q-xy-ca", type=float, default=3.0,
                   help="densidad del jerk de los estimadores X-Y ca y rel [m^2/s^5]")
    g.add_argument("--k-ff-acc-xy", type=float, default=1.0,
                   help="ganancia del feedforward de aceleracion X-Y (con rel: aceleracion de la "
                        "plataforma + perturbaciones)")
    g.add_argument("--px-ref", type=float, default=25.0,
                   help="lado en px por debajo del cual se infla el ruido de medicion")
    g.add_argument("--px-ref-z", type=float, default=0.0,
                   help="lado en px por debajo del cual se infla el ruido de la profundidad (Z) "
                        "como px_ref_z/lado_px (p. ej. 150: el ID 2 lejano casi no pesa en Z). Por "
                        "defecto 0 = sin efecto: offline 29 -> 32/36 y Gazebo 7/9 -> 6/9, sin "
                        "diferencia clara (README 15.1)")
    g = ap.add_argument_group("seguridad y fin")
    g.add_argument("--t-perdido", type=float, default=0.5,
                   help="s sin detectar que abortan el descenso (no aplica en el compromiso)")
    g.add_argument("--t-rendirse", type=float, default=8.0)
    g.add_argument("--al-perder-pad", choices=["devolver", "buscar"], default=None,
                   help="devolver: al perder el pad (fuera del compromiso) se queda quieto y pone "
                        "--modo-piloto; el script espera el siguiente intento. buscar: sigue la "
                        "prediccion, sube y espera el pad (hasta el 9 nov). Por defecto devolver "
                        "con --salida actitud y buscar con las demas")
    g.add_argument("--t-devolver", type=float, default=0.5,
                   help="s sin pad (fuera del compromiso) para devolver el control (mas --t-recuperar)")
    g.add_argument("--t-recuperar", type=float, default=1.0,
                   help="s extra sin pad subiendo nivelado (hasta --h-hover + 0.4 m) para recuperarlo "
                        "antes de devolver el control; 0 = como el 9 nov")
    g.add_argument("--sin-limite-campo", dest="limite_campo", action="store_false",
                   help="no limitar la inclinacion para mantener el pad en la imagen (salida actitud)")
    g.add_argument("--margen-campo-px", type=float, default=20.0,
                   help="margen del pad al borde de la imagen para el limite de inclinacion [px]")
    g.add_argument("--zona-activacion", type=float, default=0.6,
                   help="fraccion del centro al borde de la imagen dentro de la cual el pad se "
                        "reporta como centrado (solo es un aviso para el piloto)")
    g.add_argument("--h-devolver-min", type=float, default=0.5,
                   help="si pierde el pad mas abajo, sube nivelado hasta esta altura sobre la "
                        "plataforma antes de devolver el control (max 3 s); si ve el pad en el "
                        "camino, sigue solo. 0 = devolver en el acto a cualquier altura")
    g.add_argument("--t-buscar", type=float, default=1.5,
                   help="s para ver el pad despues de que el piloto activa la secuencia; si no, "
                        "devuelve el control")
    g.add_argument("--modo-piloto", choices=[m for m in MODOS if m != "GUIDED_NOGPS"],
                   default="ALT_HOLD",
                   help="modo al devolver el control (sin GPS: ALT_HOLD; con la palanca de "
                        "aceleracion al centro mantiene la altura)")
    g.add_argument("--un-intento", action="store_true",
                   help="termina despues del primer intento aunque se devuelva el control")
    g.add_argument("--t-seguir-sin-pad", type=float, default=1.0,
                   help="con --al-perder-pad buscar: s que, tras --t-nivelar sin pad, el dron sigue "
                        "la prediccion X-Y (velocidad acotada a --v-max-plat) mientras sube; despues "
                        "se nivela. 0 = como el 3 nov")
    g.add_argument("--a-max-plat-xy", type=float, default=0.5,
                   help="aceleracion X-Y maxima creible de la plataforma (+ perturbaciones) en el "
                        "estimador [m/s^2] (zigzag: 0.25; perturbacion del F450: ~0.1)")
    g.add_argument("--v-max-plat-z", type=float, default=0.30,
                   help="velocidad vertical maxima de la plataforma en la prediccion sin pad [m/s] "
                        "(la carrera de 25 cm a 0.3 Hz da 0.24 m/s)")
    g.add_argument("--t-comp-extra", type=float, default=3.0,
                   help="el contacto se da por hecho si el compromiso dura h_commit / v_commit + esto [s]")
    g.add_argument("--v-max-plat", type=float, default=0.30,
                   help="velocidad X-Y maxima creible de la plataforma respecto al dron [m/s]")
    g.add_argument("--v-subir-sin-pad", type=float, default=0.3,
                   help="velocidad de subida sin pad por debajo de --h-hover [m/s] (0.2 hasta el 8 nov)")
    g.add_argument("--t-nivelar", type=float, default=0.3,
                   help="s sin pad (fuera del compromiso) tras los que el dron deja de seguir la "
                        "prediccion X-Y: se nivela (actitud) o mantiene su posicion (velacc), no se "
                        "acerca a la plataforma y, por debajo de --h-hover, sube a 0.2 m/s")
    g.add_argument("--t-max", type=float, default=90.0)
    g.add_argument("--h-contacto", type=float, default=0.0)
    g.add_argument("--t-tel-max", type=float, default=0.5,
                   help="s sin altura del autopiloto que abortan el descenso (F450 por UART + "
                        "MAVProxy: huecos de hasta ~0.3 s; antes del 10 nov el limite era 0.3)")
    g.add_argument("--sin-limite", action="store_true",
                   help="desactivar el limite de velocidad de acercamiento (NO en el dron real)")
    g.add_argument("--seg-t", type=float, default=0.7,
                   help="limite de acercamiento: v_lim = (h - h_min) / T [s]")
    g.add_argument("--seg-h-min", type=float, default=0.05,
                   help="limite de acercamiento: separacion minima fuera del compromiso [m]")
    g.add_argument("--seg-v-contacto", type=float, default=0.45,
                   help="limite de acercamiento en el compromiso: velocidad relativa permitida [m/s]")
    g.add_argument("--seg-v-alejar", type=float, default=0.5,
                   help="velocidad maxima de alejamiento que exige el limite [m/s]")
    g.add_argument("--h-atorado", type=float, default=0.04,
                   help="altura estimada [m] bajo la cual, con h_ref <= 0 y sin bajar respecto a la "
                        "plataforma durante 0.2 s, se declara el contacto")
    g.add_argument("--al-tocar", choices=["desarmar", "land", "piloto"], default=None,
                   help="al contacto: desarmar (forzado), land, o piloto (no desarma: nivelado y "
                        "bajando hasta que el piloto desarme). Por defecto desarmar; piloto con actitud")
    g.add_argument("--solo-observar", action="store_true")
    g.add_argument("--etiqueta", default="",
                   help="texto libre para resumen.csv (p. ej. el perfil de la plataforma: 'suma 0.2+0.45')")
    g.add_argument("--logdir", default=os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "logs"))
    a = ap.parse_args(argv)
    act = a.salida == "actitud"
    for nombre, normal, con_act in (("align_tol", 0.05, 0.08), ("align_time", 0.8, 0.5),
                                    ("k_radio", 0.0, 0.25), ("h_commit", 0.20, 0.40)):
        if getattr(a, nombre) is None:
            setattr(a, nombre, con_act if act else normal)
    if a.q_xy is None:
        a.q_xy = 0.5 if (act or a.relativo) else 0.02
    if a.r_xy_escala is None:
        # 2 con actitud. 18 nov 2026: Gazebo pareado (Z + zigzag, 10 pares a 0.2 y 0.3 Hz)
        # 1 -> 8/20, 2 -> 11/20 (p = 0.55); offline con las mismas semillas 13/36 contra 32/36.
        # Sin diferencia significativa en Gazebo, pero las dos pruebas apuntan a 2 (README 15.2)
        a.r_xy_escala = 2.0 if act else 1.0
    if a.perdida_f450:
        a.perdida_det, a.rafaga_det = 0.05, 2.2
    return a


def configurar_modelo(a, avisar=True):
    """--modelo f450: camara real (calibracion de real/calib.json) montada como en el dron,
    con lo de arriba de la imagen hacia la cola, y la geometria de models/f450_downcam
    (= real/config_dron.json): patas a 0.157 m bajo el Pixhawk y lente a 0.10 m -> lente a
    0.057 m del pad al tocar (medido el 12 nov). Devuelve la CamaraReal (o None con el Iris).
    La usan main() (Gazebo) y tools/prueba_offline.py."""
    if a.modelo != "f450":
        return None
    camara = CamaraReal()
    a.K, a.dist = camara.K, camara.dist
    a.R_cam = R_camara("atras")
    a.alt_patas = ALT_PATAS_F450
    a.t_cam = [0.0, 0.0, CAM_BAJO_BASE_F450]
    if avisar:
        if not camara.cubre:
            print("AVISO: la imagen de Gazebo no cubre toda la imagen de la camara real.")
        print("Modelo F450: camara con la calibracion real (distorsion) y arriba de la imagen "
              "hacia la cola. Mundo: plataforma_f450.sdf; SITL con sitl/f450_sitl.parm.")
    return camara


def main():
    a = argumentos()
    camara = configurar_modelo(a)
    ent = EntradasGazebo(a.world, a.topic, robot=ROBOT[a.modelo], camara=camara)
    # antes del 4 nov faltaba fuente_z aqui: en simulacion --fuente-z se ignoraba y se
    # usaba siempre LOCAL_POSITION_NED (las corridas "B vz" y "B baro" fueron iguales)
    # --semilla (18 nov 2026): fija el ruido, el retraso, las perdidas y la perturbacion
    # inyectados para comparar dos versiones con las mismas condiciones (semillas pareadas)
    sem = (lambda i: None) if a.semilla is None else (lambda i: a.semilla * 10 + i)
    if a.semilla is not None and getattr(a, "semilla_perdida", None) is None:
        a.semilla_perdida = sem(2)
    ruido = RuidoAltura(semilla=sem(0)) if a.ruido_f450 else None
    retraso = RetrasoMAVLink(semilla=sem(1)) if a.retraso_f450 else None
    veh = Vehiculo(a.mav, ent.t_sim, fuente_z=a.fuente_z, ruido=ruido, retraso=retraso)
    if a.perturbacion_f450:
        if a.salida != "actitud":
            raise SystemExit("--perturbacion-f450 solo aplica con --salida actitud.")
        veh.perturbacion = PerturbacionActitud(ent.t_sim, semilla=sem(3))
        print("Perturbacion horizontal del F450 activada (sesgo 0.064 m/s^2, aleatoria 0.10 m/s^2).")
    try:
        Aterrizaje(a, ent, veh).correr()
    finally:
        veh.cerrar()


if __name__ == "__main__":
    main()
