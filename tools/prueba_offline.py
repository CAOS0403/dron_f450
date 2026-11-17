#!/usr/bin/env python3
"""
Prueba OFFLINE de aterrizaje_pd_ff.py: sin Gazebo y sin ArduPilot.

Corre la clase Aterrizaje real del script de control (vision, estimador,
detector de cresta, maquina de estados, logs y resumen) contra un mundo
modelado en Python:
  - reloj simulado a --rtf veces el tiempo real;
  - plataforma con los mismos perfiles de oscilar_plataforma.py;
  - camara sintetica de 1280x800 (OV9281) a 30 Hz que proyecta la textura real del pad
    (models/oscillating_platform/materials/textures/pad_anidado.png) con la
    pose verdadera del dron;
  - un modelo aproximado del lazo de velocidad de ArduCopter en GUIDED
    (P de velocidad, retraso de actitud/empuje, 40 ms de retardo de comandos,
    rafagas de viento) y telemetria a 50 Hz con 10 ms de retardo. El eje Z esta
    ajustado a los logs de Gazebo + SITL del 2 nov.

Sirve para revisar la logica y comparar configuraciones en minutos. NO
sustituye a Gazebo + SITL: el modelo del vehiculo es una aproximacion y la
camara no tiene iluminacion ni desenfoque por movimiento. Los resultados que
cuentan son los de la VM.

Ejemplos:
  python3 tools/prueba_offline.py --freq 0.3 -- --estimador ca --sync
  python3 tools/prueba_offline.py --perfil suma --amp 0.08 --freq 0.2 --amp2 0.05 --freq2 0.45 \\
      --repeticiones 3 -- --estimador ca --sync --etiqueta "suma 0.2+0.45"
  python3 tools/prueba_offline.py --campana          # la matriz de README, seccion 7
Todo lo que va despues de "--" son opciones de aterrizaje_pd_ff.py. Los logs y
resumen.csv van a logs_offline/ (no se mezclan con los de Gazebo).
"""
import collections
import contextlib
import io
import math
import os
import sys
import threading
import time
import zlib

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))
import aterrizaje_pd_ff as apf          # noqa: E402
import oscilar_plataforma as osc        # noqa: E402
from vision_pad import ALTO, ANCHO, K, R_FRD_CV   # noqa: E402

G = 9.81
Z_PLAT = 0.45            # altura media de la superficie [m]
LADO_TEX = 0.30          # lado de la textura del pad [m]
OFF_BOOT = 7.0           # t_sim - t_boot del autopiloto simulado [s]

# Telemetria simulada. SENSORES_BASE = el arnes de siempre (SITL con GPS, 50 Hz).
# SENSORES_F450 = lo medido por Carlos en el F450 sin GPS (3 nov 2026): relative_alt
# con sd 0.12 m y 0.65 m pico a pico en 60 s quieto; vz con sd 0.012 m/s y entera en
# cm/s; sin acople entre la deriva del barometro y la vz.
SENSORES_BASE = dict(telem_hz=50.0, tau_baro=2.0, ruido_vz=0.02, sesgo_vz=0.0, cuant_vz=0.0,
                     acople_vz=0.2, retraso_f450=False, retardo_act=0.04, falla_vz=None,
                     k_act=1.0, sesgo_xy=0.0, pert_xy=None)
# Respuesta de actitud del F450 (vuelos del 10-11 nov, comando del script -> actitud medida,
# 3 tramos de GUIDED_NOGPS): retardo 0.10-0.18 s y constante de tiempo 0.15-0.27 s.
# Se usa 0.13 s + 0.20 s (--actitud-f450).
ACTITUD_F450 = dict(tau_ang=0.20, retardo_act=0.13)
# Perturbacion horizontal del F450 (hover de 72 s del 12 nov con Kp 2.0 / Kd 1.5): el dron se
# inclina ~1.2 veces lo pedido (0.25-0.8 Hz), tiene un sesgo de ~0.064 m/s^2 por eje (3 cm de
# error fijo con Kp 2.0) y una perturbacion de ~0.10 m/s^2 (sd, 1 s de correlacion). Con eso
# el modelo lineal da error radial mediano 7.2 cm y 29 % del tiempo a < 5 cm (real: 6.6 cm, 33 %).
PERTURBACION_F450 = dict(k_act=1.2, sesgo_xy=0.064, pert_xy=0.10)
SENSORES_F450 = dict(tau_baro=3.0, ruido_vz=0.012, sesgo_vz=0.003, cuant_vz=0.01, acople_vz=0.0)
RUIDO_Z_F450 = 0.12


class Mundo:
    """Reloj, plataforma, dron y camara. Todo en NED con origen en el suelo bajo
    el centro de la plataforma; el dron es la posicion de base_link."""

    def __init__(self, perfil_args, rtf=1.0, semilla=0, r0=(0.15, -0.10, -2.0), viento=0.03,
                 tau_ang=0.25, ruido_z=0.0, kv_z=3.0, tau_z=0.12, sensores=None):
        self.perfil = osc.crear_perfil(perfil_args)
        self.offset, self.ramp = perfil_args.offset, perfil_args.ramp
        self.rtf = rtf
        self.rng = np.random.default_rng(semilla)
        self.lock = threading.Lock()
        self.t = 0.0
        self.r = np.array(r0, float)
        self.v = np.zeros(3)
        self.a = np.zeros(3)             # aceleracion real (sin gravedad)
        self.viento = np.zeros(3)
        self.armado = True
        self.modo = apf.GUIDED
        self.hold = self.r.copy()
        self.cmds = collections.deque()  # (t_efectivo, tipo, datos)
        self.cmd = ("pos", self.hold.copy())
        self.telem_pend = collections.deque()
        self.img = (0, None, None)
        self.n_img = 0
        self.vivo = True
        # vehiculo (aprox. ArduCopter GUIDED velaccel_control_run). Z ajustado a los logs de
        # Gazebo + SITL del 2 nov (17 corridas): P de velocidad 3, retraso 0.12 s, 40 ms
        # (error de velocidad 0.044 m/s; con 5 / 0.06 s era 0.11 m/s)
        self.kv = np.array([2.0, 2.0, kv_z])
        self.tau = np.array([0.15, 0.15, tau_z])   # actitud + empuje [s]
        self.retardo_cmd = 0.04
        self.a_max_xy, self.a_max_z = 3.5, 4.0
        self.contacto = False
        self.ang = np.zeros(2)                     # roll, pitch reales
        self.tau_ang = tau_ang                     # respuesta de actitud (salida actitud)
        self.ruido_z = ruido_z                     # deriva de la altura publicada (barometro)
        self.deriva_z = 0.0
        # telemetria: tasa, constante de tiempo de la deriva del barometro, ruido / sesgo /
        # cuantizacion de la vz y cuanto de la deriva pasa a la vz (modelo anterior: 0.2)
        self.sens = dict(SENSORES_BASE, **(sensores or {}))
        self.sesgo_vz = self.rng.normal(0.0, self.sens["sesgo_vz"])
        # entrega de la telemetria: 10 ms fijos, o rafagas de MAVProxy por UART (F450, 9 nov)
        self.retraso = apf.RetrasoMAVLink(semilla=semilla + 1000) \
            if self.sens["retraso_f450"] else None
        self.v_sube, self.v_baja = 2.5, 1.5        # WP_SPD_UP / WP_SPD_DN
        self.t_quieto = 0.0
        self.sigma_viento = np.array([viento, viento, viento / 2])   # [m/s^2]
        self._preparar_textura()
        self.vehiculo = None

    def sesgo_ekf(self, t):
        """--falla-vz: la vz del EKF se va a +4 m/s (cree que baja) en 1 s, como con el
        Pixhawk montado rigido (sesion 040). El lazo vertical del vehiculo usa esa vz."""
        t0 = self.sens["falla_vz"]
        return 0.0 if t0 is None or t < t0 else 4.0 * min(1.0, t - t0)

    # ---------------- plataforma ----------------
    def z_plat(self, t):
        r = min(1.0, t / self.ramp) if self.ramp > 0 else 1.0
        return self.offset + r * self.perfil(t)

    def vz_plat(self, t, h=1e-3):
        return (self.z_plat(t + h) - self.z_plat(t - h)) / (2 * h) if t > h else 0.0

    # ---------------- camara sintetica ----------------
    def _preparar_textura(self):
        ruta = os.path.join(RAIZ, "models/oscillating_platform/materials/textures/pad_anidado.png")
        self.tex = cv2.imread(ruta, cv2.IMREAD_GRAYSCALE)
        if self.tex is None:
            raise SystemExit(f"No se pudo leer {ruta}")
        self.s_tex = LADO_TEX / self.tex.shape[1]
        # fondo: suelo (gris oscuro) con la superficie de la plataforma 0.70 x 0.60 m
        self.s_fondo = 0.005
        n = int(3.0 / self.s_fondo)
        self.fondo = np.full((n, n), 95, np.uint8)
        c = n // 2
        hx, hy = int(0.35 / self.s_fondo), int(0.30 / self.s_fondo)
        self.fondo[c - hy:c + hy, c - hx:c + hx] = 215
        self.c_fondo = c

    def _homografia(self, escala, centro_px, d_sup, R_wc, C):
        # pixel (u, v) de la imagen fuente -> punto NED de la superficie
        # u a la derecha = Este, v hacia abajo = Sur (vista desde arriba, sin espejo)
        A = np.array([[0.0, -escala, centro_px * escala],
                      [escala, 0.0, -centro_px * escala],
                      [0.0, 0.0, d_sup]])
        A[:, 2] -= C
        return K @ R_wc.T @ A

    def render(self, t, r, att):
        d_sup = -(Z_PLAT + self.z_plat(t))
        R_wc = apf.R_ned_frd(*att) @ R_FRD_CV
        C = r + apf.R_ned_frd(*att) @ np.array([0.0, 0.0, apf.CAM_BAJO_BASE])
        Hf = self._homografia(self.s_fondo, self.c_fondo, d_sup, R_wc, C)
        img = cv2.warpPerspective(self.fondo, Hf, (ANCHO, ALTO), flags=cv2.INTER_LINEAR,
                                  borderValue=95)
        Hp = self._homografia(self.s_tex, self.tex.shape[1] / 2.0, d_sup, R_wc, C)
        pad = cv2.warpPerspective(self.tex, Hp, (ANCHO, ALTO), flags=cv2.INTER_AREA,
                                  borderValue=0)
        mask = cv2.warpPerspective(np.full_like(self.tex, 255), Hp, (ANCHO, ALTO),
                                   flags=cv2.INTER_NEAREST, borderValue=0)
        img = np.where(mask > 0, pad, img)
        img = cv2.GaussianBlur(img, (3, 3), 0.6)
        ruido = self.rng.normal(0.0, 2.0, img.shape)
        return np.clip(img + ruido, 0, 255).astype(np.uint8)

    # ---------------- dinamica ----------------
    def _paso(self, dt):
        t = self.t
        while self.cmds and self.cmds[0][0] <= t:
            _, tipo, datos = self.cmds.popleft()
            self.cmd = (tipo, datos)
        z_sup = Z_PLAT + self.z_plat(t)
        pies = -self.r[2] - apf.ALT_PATAS
        if not self.armado:
            if self.contacto or pies <= z_sup + 1e-4:
                self.contacto = True
                self.r[2] = -(z_sup + apf.ALT_PATAS)
                self.v = np.array([0.0, 0.0, -self.vz_plat(t)])
                self.a[:] = 0.0
                return
            self.a = np.array([0.0, 0.0, G]) * 0.8 + 0.2 * self.a
        else:
            tipo, d = self.cmd
            if tipo == "att":
                # GUIDED_NOGPS: angulos -> aceleracion horizontal; empuje = tasa de ascenso
                roll_c, pitch_c, th = d
                self.ang += (np.array([roll_c, pitch_c]) - self.ang) * (dt / self.tau_ang)
                vc = (th - 0.5) * 2.0 * (self.v_sube if th >= 0.5 else self.v_baja)
                a_h = self.sens["k_act"] * np.array([-G * math.tan(self.ang[1]),
                                                     G * math.tan(self.ang[0])]) - self.sens["sesgo_xy"]
                a_z = self.kv[2] * (-vc - (self.v[2] + self.sesgo_ekf(t)))
                self.a[:2] = a_h
                self.a[2] += (min(max(a_z, -self.a_max_z), self.a_max_z) - self.a[2]) * (dt / self.tau[2])
                sig = np.array(self.sigma_viento, float)
                if self.sens["pert_xy"] is not None:
                    sig[:2] = self.sens["pert_xy"]
                self.viento += (-self.viento * dt + self.rng.normal(0, 1, 3) * sig * math.sqrt(2 * dt))
                # piloto: si el dron esta apoyado y se le pide bajar a fondo 1 s, desarma
                apoyado = self.contacto_armado(t)
                self.t_quieto = self.t_quieto + dt if (apoyado and th < 0.05) else 0.0
                if self.t_quieto > 1.0:
                    self.armado = False
                self.v += (self.a + self.viento) * dt
                self.r += self.v * dt
                self._apoyo(t, z_sup)
                return
            if tipo == "pos":
                v_cmd, a_ff = 1.0 * (d - self.r), np.zeros(3)
            elif tipo == "velacc":
                v_cmd, a_ff = d
            elif tipo == "pva":
                v_cmd, a_ff = d[1] + 1.0 * (d[0] - self.r), d[2]
            else:                                   # accel
                v_cmd, a_ff = self.v.copy(), d
            v_cmd = np.array(v_cmd, float)
            a_des = np.asarray(a_ff, float) + self.kv * (v_cmd - self.v)
            n = math.hypot(a_des[0], a_des[1])
            if n > self.a_max_xy:
                a_des[:2] *= self.a_max_xy / n
            a_des[2] = min(max(a_des[2], -self.a_max_z), self.a_max_z)
            self.a += (a_des - self.a) * (dt / self.tau)
            # rafagas: ruido de primer orden (tau 1 s)
            self.viento += (-self.viento * dt + self.rng.normal(0, 1, 3) *
                            self.sigma_viento * math.sqrt(2 * dt))
        self.v += (self.a + (self.viento if self.armado else 0.0)) * dt
        self.r += self.v * dt
        self._apoyo(t, z_sup)
        self.ang = np.array([math.atan2(self.a[1], G), -math.atan2(self.a[0], G)])

    def _apoyo(self, t, z_sup):
        if -self.r[2] - apf.ALT_PATAS < z_sup and math.hypot(self.r[0], self.r[1]) < 0.35:
            self.r[2] = -(z_sup + apf.ALT_PATAS)       # apoyado en la plataforma
            self.v[2] = min(self.v[2], -self.vz_plat(t))

    def contacto_armado(self, t):
        return -self.r[2] - apf.ALT_PATAS <= Z_PLAT + self.z_plat(t) + 0.005

    def actitud(self):
        return np.array([self.ang[0], self.ang[1], 0.0])

    def correr(self):
        dt = 0.002
        k = 0
        pared0 = time.time()
        t_img = 0.0
        while self.vivo:
            objetivo = pared0 + self.t / self.rtf
            espera = objetivo - time.time()
            if espera > 0:
                time.sleep(espera)
            with self.lock:
                self._paso(dt)
                self.t += dt
                k += 1
                t, r, v, att = self.t, self.r.copy(), self.v.copy(), self.actitud()
            veh = self.vehiculo
            n_tel = max(1, int(round(1.0 / (self.sens["telem_hz"] * dt))))
            if veh is not None and k % n_tel == 0:       # telemetria, llega 10 ms despues
                # barometro/EKF sin GPS: deriva lenta (Ornstein-Uhlenbeck, constante tau_baro,
                # desv. ruido_z) + ruido blanco pequeno
                dtp = n_tel * dt
                tau_b = self.sens["tau_baro"]
                dz = -self.deriva_z * dtp / tau_b + self.ruido_z * math.sqrt(2 * dtp / tau_b) * \
                    self.rng.normal()
                self.deriva_z += dz
                ruido = self.rng.normal(0, [0.003, 0.003, 0.005, 0.01, 0.01, self.sens["ruido_vz"]])
                ruido[2] += self.deriva_z
                ruido[5] += dz / dtp * self.sens["acople_vz"] + self.sesgo_vz + self.sesgo_ekf(t)
                x = np.concatenate([r, v]) + ruido
                if self.sens["cuant_vz"] > 0:            # GLOBAL_POSITION_INT.vz: entero en cm/s
                    q = self.sens["cuant_vz"]
                    x[5] = round(x[5] / q) * q
                t_ent = self.retraso.liberar(t) if self.retraso is not None else t + 0.010
                # barometro (SCALED_PRESSURE): altura real + la misma deriva + ruido; la
                # vibracion y la varianza del EKF son las del F450 sobre espuma
                extra = dict(baro=-r[2] + self.deriva_z + self.rng.normal(0, 0.05),
                             vib=18.0 + self.rng.normal(0, 3.0), clip=0, var=0.02)
                self.telem_pend.append((t_ent, t, x, att, extra))
            while self.telem_pend and self.telem_pend[0][0] <= t and veh is not None:
                _, tm, x, at, extra = self.telem_pend.popleft()
                veh.publicar(tm - OFF_BOOT, x, at, extra)
            if t - t_img >= 1.0 / 30.0 - 1e-9:            # camara 30 Hz
                t_img = t
                gris = self.render(t, r, att)
                self.n_img += 1
                with self.lock:
                    self.img = (self.n_img, t, gris)

    # ---------------- interfaz para los mocks ----------------
    def comando(self, tipo, datos):
        with self.lock:
            ret = self.sens["retardo_act"] if tipo == "att" else self.retardo_cmd
            self.cmds.append((self.t + ret, tipo, datos))


class EntradasMock:
    """Misma interfaz que EntradasGazebo."""

    def __init__(self, mundo):
        self.m = mundo

    def t_sim(self):
        with self.m.lock:
            return self.m.t

    def ultima_imagen(self):
        with self.m.lock:
            return self.m.img

    def verdad(self):
        m = self.m
        with m.lock:
            t, r = m.t, m.r.copy()
        return {"plat_z": m.z_plat(t), "plat_vz": m.vz_plat(t),
                "dron": np.array([r[0], r[1], -r[2]])}


class VehiculoMock:
    """Misma interfaz que Vehiculo (MAVLink). fuente 'vz': la altura es la integral de
    la vz publicada, como Vehiculo con --fuente-z vz en el dron real."""

    def __init__(self, mundo, fuente="local"):
        self.m = mundo
        self.fuente = fuente
        self.vz_ant = None
        self.z_int = 0.0
        self.sync = apf.SincroTiempo()
        for _ in range(3):
            self.sync.muestra(OFF_BOOT, 0.0)
        self.pos = apf.Historial()
        self.att = apf.Historial(angulos=True)
        self.baro = collections.deque(maxlen=200)
        self.vib = collections.deque(maxlen=120)
        self.ekf_var = collections.deque(maxlen=50)
        self.n_pub = 0
        mundo.vehiculo = self

    armado = property(lambda s: s.m.armado)
    modo = property(lambda s: s.m.modo)

    def elegir_fuente(self, espera=0.0):
        return self.fuente

    def publicar(self, tb, x, att, extra=None):
        x = np.array(x, float)
        self.n_pub += 1
        if extra is not None:            # 50 Hz -> barometro 20 Hz, vibracion 10 Hz, EKF 5 Hz
            if self.n_pub % 2 == 0:
                self.baro.append((tb, extra["baro"]))
            if self.n_pub % 5 == 0:
                self.vib.append((tb, extra["vib"], extra["clip"]))
            if self.n_pub % 10 == 0:
                self.ekf_var.append((tb, extra["var"], 167))
        if self.fuente == "vz":
            if self.vz_ant is None:
                self.z_int = x[2]
            else:
                self.z_int += 0.5 * (x[5] + self.vz_ant[1]) * (tb - self.vz_ant[0])
            self.vz_ant = (tb, x[5])
            x[2] = self.z_int
        self.pos.agregar(tb, x)
        self.att.agregar(tb, att)

    def leer_param(self, nombre, timeout=0.0):
        return {"GUID_OPTIONS": 0.0, "WP_SPD_UP": self.m.v_sube, "WP_SPD_DN": self.m.v_baja,
                "FS_GCS_ENABLE": 1.0, "GUID_TIMEOUT": 3.0}.get(nombre)

    def enviar_actitud(self, roll, pitch, yaw, thrust):
        self.m.comando("att", (float(roll), float(pitch), float(thrust)))

    def t_boot_ms(self):
        return 0

    def enviar_velacc(self, v_ned, a_ned, yaw):
        self.m.comando("velacc", (np.array(v_ned, float), np.array(a_ned, float)))

    def enviar_accel(self, a_ned, yaw):
        self.m.comando("accel", np.array(a_ned, float))

    def enviar_pva(self, p_ned, v_ned, a_ned, yaw):
        self.m.comando("pva", (np.array(p_ned, float), np.array(v_ned, float),
                               np.array(a_ned, float)))

    def mantener_posicion(self, ned, yaw):
        self.m.comando("pos", np.array(ned, float))

    def desarmar_forzado(self):
        with self.m.lock:
            self.m.armado = False

    def modo_land(self):
        self.desarmar_forzado()

    def edad_telemetria(self, t_sim):
        tb_pos, _ = self.pos.ultimo()
        return float("nan") if tb_pos is None else t_sim - OFF_BOOT - tb_pos

    def estado(self, t_sim):
        tb_pos, x = self.pos.ultimo()
        _, att = self.att.ultimo()
        if x is None or att is None:
            return None
        dt = min(max(t_sim - OFF_BOOT - tb_pos, 0.0), 0.35)
        return x[:3] + x[3:] * dt, x[3:].copy(), att

    def cerrar(self):
        pass


def una_corrida(perfil_args, argv_script, rtf=1.0, semilla=0, silencioso=False,
                t_inicio=None, viento=0.03, tau_ang=0.25, ruido_z=0.0, kv_z=3.0, tau_z=0.12,
                sensores=None):
    """Una corrida completa. Devuelve la fila de resumen.csv."""
    a = apf.argumentos(argv_script)
    a.semilla_perdida = semilla + 7
    if not any(x.startswith("--logdir") for x in argv_script):
        a.logdir = os.path.join(RAIZ, "logs_offline")
    rng = np.random.default_rng(semilla)
    r0 = (rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), -2.0)
    mundo = Mundo(perfil_args, rtf=rtf, semilla=semilla, r0=r0, viento=viento,
                  tau_ang=tau_ang, ruido_z=ruido_z, kv_z=kv_z, tau_z=tau_z, sensores=sensores)
    if a.salida == "actitud":
        mundo.modo = apf.GUIDED_NOGPS
    # el script arranca en una fase distinta de la oscilacion en cada repeticion
    t_inicio = rng.uniform(4.0, 14.0) if t_inicio is None else t_inicio
    if mundo.sens["falla_vz"] is not None:        # --falla-vz: s despues de arrancar el script
        mundo.sens["falla_vz"] = t_inicio + mundo.sens["falla_vz"]
    with mundo.lock:
        mundo.t = 0.0
    hilo = threading.Thread(target=mundo.correr, daemon=True)
    hilo.start()
    while EntradasMock(mundo).t_sim() < t_inicio:
        time.sleep(0.01)
    fuente = "vz" if a.fuente_z == "vz" else "local"
    ent, veh = EntradasMock(mundo), VehiculoMock(mundo, fuente)
    salida = io.StringIO()
    try:
        with contextlib.redirect_stdout(salida) if silencioso else contextlib.nullcontext():
            fila = apf.Aterrizaje(a, ent, veh).correr()
    finally:
        mundo.vivo = False
        hilo.join(timeout=2)
    if fila is not None:
        fila["_salida"] = salida.getvalue()
    return fila


def perfil_desde(argv):
    return osc.parser().parse_args(argv)


# Matriz de comparacion (README, seccion 7). (nombre, args de la plataforma, args del script)
CAMPANA = []
for f in (0.1, 0.2, 0.3, 0.5):
    CAMPANA.append((f"seno {f} Hz | armonico", ["--freq", str(f)],
                    ["--estimador", "armonico", "--freq", str(f), "--sync"]))
    CAMPANA.append((f"seno {f} Hz | ca", ["--freq", str(f)], ["--estimador", "ca", "--sync"]))
_NO_SENO = [
    ("suma 0.2+0.45", ["--perfil", "suma", "--amp", "0.08", "--freq", "0.2",
                       "--amp2", "0.05", "--freq2", "0.45"]),
    ("cambio 0.2<->0.4", ["--perfil", "cambio", "--freq", "0.2", "--freq2", "0.4",
                          "--t-cambio", "10"]),
    ("aleatorio 0.1-0.5", ["--perfil", "aleatorio", "--freq", "0.1", "--freq2", "0.5",
                           "--semilla", "3"]),
]
for nombre, pa in _NO_SENO:
    # el armonico recibe la frecuencia "nominal" (la primera), como si se supusiera conocida
    CAMPANA.append((f"{nombre} | armonico (f={pa[pa.index('--freq') + 1]})", pa,
                    ["--estimador", "armonico", "--freq", pa[pa.index("--freq") + 1], "--sync"]))
    CAMPANA.append((f"{nombre} | ca", pa, ["--estimador", "ca", "--sync"]))


def main():
    if "--" in sys.argv:
        k = sys.argv.index("--")
        propios, script = sys.argv[1:k], sys.argv[k + 1:]
    else:
        propios, script = sys.argv[1:], []
    ap = osc.parser()
    ap.description = __doc__
    ap.add_argument("--rtf", type=float, default=1.0, help="tiempo simulado / tiempo real")
    ap.add_argument("--repeticiones", type=int, default=1)
    ap.add_argument("--semilla-base", type=int, default=0)
    ap.add_argument("--campana", action="store_true",
                    help="correr la matriz de comparacion (armonico vs ca, seno y no senoidales)")
    ap.add_argument("--verbose", action="store_true", help="mostrar la salida del script")
    ap.add_argument("--tau-ang", type=float, default=0.25,
                    help="salida actitud: constante de tiempo de la respuesta de actitud [s]")
    ap.add_argument("--kv-z", type=float, default=3.0,
                    help="P del lazo de velocidad vertical del vehiculo (3 = ajuste a Gazebo)")
    ap.add_argument("--tau-z", type=float, default=0.12,
                    help="retraso del empuje [s] (0.12 = ajuste a Gazebo)")
    ap.add_argument("--ruido-z", type=float, default=0.0,
                    help="deriva lenta de la altura publicada [m] (barometro sin GPS)")
    ap.add_argument("--sensores-f450", action="store_true",
                    help="telemetria vertical como la del F450 sin GPS (barometro sd 0.12 m con "
                         "deriva, vz sd 0.012 m/s en cm/s); fija --ruido-z 0.12")
    ap.add_argument("--retraso-f450", action="store_true",
                    help="entrega de la telemetria como MAVProxy por UART en el F450 (rafagas: "
                         "mediana 4 ms, p95 ~170 ms, maximo 300 ms)")
    ap.add_argument("--retardo-act", type=float, default=0.04,
                    help="salida actitud: retardo del comando de actitud [s] (F450: 0.13)")
    ap.add_argument("--actitud-f450", action="store_true",
                    help="respuesta de actitud identificada en el F450 (10-11 nov): "
                         "--tau-ang 0.20 --retardo-act 0.13")
    ap.add_argument("--perturbacion-f450", action="store_true",
                    help="perturbacion horizontal medida en el F450 (12 nov): el dron se inclina "
                         "1.2 veces lo pedido, sesgo de 0.064 m/s^2 por eje y perturbacion de "
                         "0.10 m/s^2 (sd)")
    ap.add_argument("--falla-vz", type=float, default=None,
                    help="segundos despues de arrancar el script en que la vz del EKF se va a "
                         "+4 m/s, como con el Pixhawk montado rigido (prueba del monitor de altura)")
    ap.add_argument("--telem-hz", type=float, default=50.0,
                    help="tasa de la telemetria del autopiloto (F450 por MAVProxy: 4 Hz)")
    ap.add_argument("--viento", type=float, default=0.03,
                    help="desv. de las rafagas [m/s^2] (0 = sin viento, como Gazebo)")
    ap.add_argument("--filtro", default="",
                    help="con --campana, correr solo las condiciones que contengan este texto")
    args = ap.parse_args(propios)
    sensores = dict(SENSORES_F450) if args.sensores_f450 else {}
    sensores["telem_hz"] = args.telem_hz
    sensores["retraso_f450"] = args.retraso_f450
    sensores["retardo_act"] = args.retardo_act
    sensores["falla_vz"] = args.falla_vz
    if args.perturbacion_f450:
        sensores.update(PERTURBACION_F450)
    if args.actitud_f450:
        args.tau_ang = ACTITUD_F450["tau_ang"]
        sensores["retardo_act"] = ACTITUD_F450["retardo_act"]
    if args.sensores_f450:
        args.ruido_z = RUIDO_Z_F450

    trabajos = []
    if args.campana:
        for nombre, pa, sa in CAMPANA:
            if args.filtro and args.filtro not in nombre:
                continue
            trabajos.append((nombre, perfil_desde(pa), sa + ["--etiqueta", nombre] + script))
    else:
        nombre = " ".join(script) or "por defecto"
        trabajos.append((nombre, args, script))

    print(f"{'condicion':45s} rep resultado   t[s]  e_xy[cm] v_rel[m/s] vz_plat  RMS_h[cm] espera[s]")
    for nombre, pa, sa in trabajos:
        for rep in range(args.repeticiones):
            semilla = args.semilla_base + 1000 * rep + zlib.crc32(nombre.encode()) % 997
            fila = una_corrida(pa, sa, rtf=args.rtf, semilla=semilla,
                               silencioso=not args.verbose, viento=args.viento,
                               tau_ang=args.tau_ang, ruido_z=args.ruido_z,
                               kv_z=args.kv_z, tau_z=args.tau_z, sensores=sensores)
            if fila is None:
                print(f"{nombre:45s} {rep:3d} (sin resultado)")
                continue
            g = lambda k, f=1.0: (f"{float(fila[k]) * f:8.2f}" if fila.get(k) not in (None, "") # noqa
                                  else "     -  ")
            print(f"{nombre:45s} {rep:3d} {fila['resultado']:10s} {g('t_aterrizaje')} "
                  f"{g('e_xy_real', 100)} {g('v_rel_real')}   {g('vz_plat_real')} "
                  f"{g('rms_h', 100)} {g('t_espera_sync')}", flush=True)


if __name__ == "__main__":
    main()
