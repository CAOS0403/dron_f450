#!/usr/bin/env python3
"""
Prueba OFFLINE de aterrizaje_pd_ff.py: sin Gazebo y sin ArduPilot.

Corre la clase Aterrizaje real del script de control (vision, estimador,
detector de cresta, maquina de estados, logs y resumen) contra un mundo
modelado en Python:
  - reloj simulado a --rtf veces el tiempo real;
  - plataforma con los mismos perfiles de oscilar_plataforma.py, incluido el zigzag
    X-Y (--xy zigzag, scripts/trayectoria_xy.py): la superficie y el pad se trasladan
    y el dron apoyado se mueve con ellos;
  - camara sintetica de 1280x800 (OV9281) a 30 Hz que proyecta la textura real del pad
    (models/oscillating_platform/materials/textures/pad_anidado.png) con la
    pose verdadera del dron;
  - un modelo aproximado del lazo de velocidad de ArduCopter en GUIDED
    (P de velocidad, retraso de actitud/empuje, 40 ms de retardo de comandos,
    rafagas de viento) y telemetria a 50 Hz con 10 ms de retardo. El eje Z esta
    ajustado a los logs de Gazebo + SITL del 2 nov. Opcional: arrastre aerodinamico
    lineal (--arrastre) y sesgo de nivel del IMU (--sesgo-nivel).

Sirve para revisar la logica y comparar configuraciones en minutos. NO
sustituye a Gazebo + SITL: el modelo del vehiculo es una aproximacion y la
camara no tiene iluminacion ni desenfoque por movimiento. Los resultados que
cuentan son los de la VM.

Ejemplos:
  python3 tools/prueba_offline.py --freq 0.3 -- --estimador ca --sync
  python3 tools/prueba_offline.py --perfil suma --amp 0.08 --freq 0.2 --amp2 0.05 --freq2 0.45 \\
      --repeticiones 3 -- --estimador ca --sync --etiqueta "suma 0.2+0.45"
  python3 tools/prueba_offline.py --campana          # la matriz de README, seccion 7
  python3 tools/prueba_offline.py --xy zigzag --amp 0 -- --salida actitud --fuente-z vz
  python3 tools/prueba_offline.py --campana-xy --repeticiones 3    # README, seccion 12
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
sys.path.append(os.path.join(RAIZ, "real"))
sys.path.append(os.path.join(RAIZ, "tools"))
import aterrizaje_pd_ff as apf          # noqa: E402
import aterrizaje_tiempo_real           # noqa: E402
# 23 nov 2026: capa del modo --sync-modo tiempo_real (sin el, Aterrizaje es el original)
aterrizaje_tiempo_real.instalar(apf)
import oscilar_plataforma as osc        # noqa: E402
import trayectoria_xy                   # noqa: E402
from vision_pad import ALTO, ANCHO, FUENTE_F450, K, R_FRD_CV, CamaraReal   # noqa: E402

# un hilo de OpenCV por proceso: la prueba corre en tiempo real y varias corridas en paralelo
# con los hilos por defecto saturaban la maquina (factor de tiempo real 0.36-0.67, 16 nov)
cv2.setNumThreads(1)
G = 9.81
Z_PLAT = 0.45            # altura media de la superficie [m]
LADO_TEX = 0.30          # lado de la textura del pad [m]
# --anillo (23 nov 2026): pad REAL del F450 con el anillo de IDs 10-17 en sus posiciones medidas
# (real/pad_layout_20261119.json; textura de tools/generar_pad_anillo.py) y el detector del dron
# (real/detector_anillo.py, copia de dron_real_prueba/pi/real/)
LAYOUT_ANILLO = os.path.join(RAIZ, "real", "pad_layout_20261119.json")
TEX_ANILLO = os.path.join(RAIZ, "models/oscillating_platform/materials/textures/pad_anillo.png")
LADO_TEX_ANILLO = 0.32
_DETECTOR_ORIGINAL = apf.DetectorPad
REALISMO_B5 = False                  # --realismo b5 (lo fija main)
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
# Respuesta vertical del vuelo (23-24 nov, receta de tools/analizar_vuelos_reales.py: vcU -> vU,
# retardo 0.31 s, tau 0.30 s). Valores de la prueba offline que la reproducen con esa receta
# (--realismo b5; ver resultados_offline/recalibracion_b5.md).
VERTICAL_B5 = dict(kv_z=4.0, tau_z=0.08, retardo_z_extra=0.10)   # da T 0.30 s, tau 0.33 s


class Mundo:
    """Reloj, plataforma, dron y camara. Todo en NED con origen en el suelo bajo
    el centro de la plataforma; el dron es la posicion de base_link."""

    def __init__(self, perfil_args, rtf=1.0, semilla=0, r0=(0.15, -0.10, -2.0), viento=0.03,
                 tau_ang=0.25, ruido_z=0.0, kv_z=3.0, tau_z=0.12, sensores=None, arrastre=0.0,
                 sesgo_nivel=(0.0, 0.0), vibracion=0.0, tapar=None, modelo="iris", anillo=False):
        self.anillo = anillo
        self.perfil = osc.crear_perfil(perfil_args)
        # geometria y camara (16 nov 2026): con el F450, la del modelo de Gazebo y el dron real:
        # imagen ideal de 1440 x 990 (f 900 px, la de models/f450_downcam) convertida con
        # CamaraReal a la de la OV9281 (calibracion real, distorsion), arriba de la imagen = cola,
        # lente 0.10 m bajo el Pixhawk y patas a 0.157 m
        self.f450 = modelo == "f450"
        if self.f450:
            ws, hs, fs = FUENTE_F450
            self.K_src = np.array([[fs, 0.0, (ws - 1) / 2.0], [0.0, fs, (hs - 1) / 2.0], [0.0, 0.0, 1.0]])
            self.tam_src = (ws, hs)
            self.R_cam = apf.R_camara("atras")
            self.cam_bajo = apf.CAM_BAJO_BASE_F450
            self.alt_patas = apf.ALT_PATAS_F450
            self.camara = CamaraReal()
        else:
            self.K_src, self.tam_src, self.R_cam = K, (ANCHO, ALTO), R_FRD_CV
            self.cam_bajo, self.alt_patas, self.camara = apf.CAM_BAJO_BASE, apf.ALT_PATAS, None
        self.tray = trayectoria_xy.crear_trayectoria(perfil_args)     # None = quieta en X-Y
        self.arrastre = arrastre                   # arrastre lineal [1/s]
        self.vibracion = math.radians(vibracion)   # sd de la actitud de la camara por cuadro
        self.tapar = tapar                          # (inicio, duracion) [s desde que se ve el pad]
        self.t_script = None
        self.rng_vib = np.random.default_rng(semilla + 777)
        self.sesgo = np.radians(np.array(sesgo_nivel, float))   # roll, pitch: reportado - real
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
        self.hist_vc = collections.deque()   # (t, tasa de ascenso pedida) para retardo_z_extra
        self.hist_pose = collections.deque() # (t, r, att) para retardo_cam_extra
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

    def xy_plat(self, t):
        """(N, E, vN, vE) del centro de la plataforma. La trayectoria esta en el marco de
        Gazebo (x = Este, y = Norte)."""
        if self.tray is None:
            return 0.0, 0.0, 0.0, 0.0
        x, y, vx, vy, _, _ = self.tray(t)
        return y, x, vy, vx

    # ---------------- camara sintetica ----------------
    def _preparar_textura(self):
        ruta = os.path.join(RAIZ, "models/oscillating_platform/materials/textures/pad_anidado.png")
        lado = LADO_TEX
        if self.anillo:
            ruta, lado = TEX_ANILLO, LADO_TEX_ANILLO
            if not os.path.exists(ruta):
                import generar_pad_anillo
                generar_pad_anillo.generar(LAYOUT_ANILLO, LADO_TEX_ANILLO * 1000.0, 6.0, ruta)
        self.tex = cv2.imread(ruta, cv2.IMREAD_GRAYSCALE)
        if self.tex is None:
            raise SystemExit(f"No se pudo leer {ruta}")
        self.s_tex = lado / self.tex.shape[1]
        # fondo: suelo (gris oscuro) con la superficie de la plataforma 0.70 x 0.60 m
        self.s_fondo = 0.005
        n = int(3.0 / self.s_fondo)
        self.fondo = np.full((n, n), 95, np.uint8)
        c = n // 2
        hx, hy = int(0.35 / self.s_fondo), int(0.30 / self.s_fondo)
        self.fondo[c - hy:c + hy, c - hx:c + hx] = 215
        self.c_fondo = c

    def _homografia(self, escala, centro_px, d_sup, R_wc, C, off=(0.0, 0.0)):
        # pixel (u, v) de la imagen fuente -> punto NED de la superficie
        # u a la derecha = Este, v hacia abajo = Sur (vista desde arriba, sin espejo);
        # off = (N, E) del centro de la plataforma
        A = np.array([[0.0, -escala, centro_px * escala + off[0]],
                      [escala, 0.0, -centro_px * escala + off[1]],
                      [0.0, 0.0, d_sup]])
        A[:, 2] -= C
        return self.K_src @ R_wc.T @ A

    def render(self, t, r, att):
        d_sup = -(Z_PLAT + self.z_plat(t))
        off = self.xy_plat(t)[:2]
        R_wc = apf.R_ned_frd(*att) @ self.R_cam
        C = r + apf.R_ned_frd(*att) @ np.array([0.0, 0.0, self.cam_bajo])
        tam = self.tam_src
        Hf = self._homografia(self.s_fondo, self.c_fondo, d_sup, R_wc, C, off)
        img = cv2.warpPerspective(self.fondo, Hf, tam, flags=cv2.INTER_LINEAR,
                                  borderValue=95)
        Hp = self._homografia(self.s_tex, self.tex.shape[1] / 2.0, d_sup, R_wc, C, off)
        pad = cv2.warpPerspective(self.tex, Hp, tam, flags=cv2.INTER_AREA,
                                  borderValue=0)
        mask = cv2.warpPerspective(np.full_like(self.tex, 255), Hp, tam,
                                   flags=cv2.INTER_NEAREST, borderValue=0)
        img = np.where(mask > 0, pad, img)
        img = cv2.GaussianBlur(img, (3, 3), 0.6)
        ruido = self.rng.normal(0.0, 2.0, img.shape)
        img = np.clip(img + ruido, 0, 255).astype(np.uint8)
        if self.camara is not None:          # F450: imagen de la OV9281 con su distorsion
            img = self.camara.aplicar(img)
        return img

    # ---------------- dinamica ----------------
    def _paso(self, dt):
        t = self.t
        a_arr = np.zeros(3)
        while self.cmds and self.cmds[0][0] <= t:
            _, tipo, datos = self.cmds.popleft()
            self.cmd = (tipo, datos)
        z_sup = Z_PLAT + self.z_plat(t)
        pies = -self.r[2] - self.alt_patas
        if not self.armado:
            if self.contacto or pies <= z_sup + 1e-4:
                self.contacto = True
                _, _, vN, vE = self.xy_plat(t)
                self.r[2] = -(z_sup + self.alt_patas)
                self.v = np.array([vN, vE, -self.vz_plat(t)])     # friccion: va con la plataforma
                self.r[:2] += self.v[:2] * dt
                self.a[:] = 0.0
                return
            self.a = np.array([0.0, 0.0, G]) * 0.8 + 0.2 * self.a
        else:
            tipo, d = self.cmd
            if tipo == "att":
                # GUIDED_NOGPS: angulos -> aceleracion horizontal; empuje = tasa de ascenso
                roll_c, pitch_c, th = d
                # el autopiloto lleva SU estimacion de la actitud al comando: con un sesgo de
                # nivel, la actitud real queda en comando - sesgo
                obj = np.array([roll_c, pitch_c]) - self.sesgo
                self.ang += (obj - self.ang) * (dt / self.tau_ang)
                vc = (th - 0.5) * 2.0 * (self.v_sube if th >= 0.5 else self.v_baja)
                ext = self.sens.get("retardo_z_extra", 0.0)
                if ext > 0:      # retardo extra solo del empuje (F450, 23 nov: ~0.34 s en total)
                    self.hist_vc.append((t, vc))
                    while len(self.hist_vc) > 1 and self.hist_vc[1][0] <= t - ext:
                        self.hist_vc.popleft()
                    vc = self.hist_vc[0][1] if self.hist_vc[0][0] <= t - ext else 0.0
                a_h = self.sens["k_act"] * np.array([-G * math.tan(self.ang[1]),
                                                     G * math.tan(self.ang[0])]) - self.sens["sesgo_xy"]
                a_h -= self.arrastre * self.v[:2]
                a_z = self.kv[2] * (-vc - (self.v[2] + self.sesgo_ekf(t)))
                self.a[:2] = a_h
                self.a[2] += (min(max(a_z, -self.a_max_z), self.a_max_z) - self.a[2]) * (dt / self.tau[2])
                sig = np.array(self.sigma_viento, float)
                if self.sens["pert_xy"] is not None:
                    sig[:2] = self.sens["pert_xy"]
                tp = self.sens.get("pert_tau", 1.0)   # correlacion de la perturbacion [s] (B4: 1 s)
                self.viento += (-self.viento * dt / tp + self.rng.normal(0, 1, 3) * sig * math.sqrt(2 * dt / tp))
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
            a_arr = np.array([self.arrastre * self.v[0], self.arrastre * self.v[1], 0.0])
            # rafagas: ruido de primer orden (tau 1 s)
            self.viento += (-self.viento * dt + self.rng.normal(0, 1, 3) *
                            self.sigma_viento * math.sqrt(2 * dt))
        self.v += (self.a - a_arr + (self.viento if self.armado else 0.0)) * dt
        self.r += self.v * dt
        self._apoyo(t, z_sup)
        self.ang = np.array([math.atan2(self.a[1], G), -math.atan2(self.a[0], G)])

    def _apoyo(self, t, z_sup):
        pN, pE, vN, vE = self.xy_plat(t)
        if -self.r[2] - self.alt_patas < z_sup and math.hypot(self.r[0] - pN, self.r[1] - pE) < 0.35:
            self.r[2] = -(z_sup + self.alt_patas)       # apoyado en la plataforma
            self.v[2] = min(self.v[2], -self.vz_plat(t))
            self.v[:2] = (vN, vE)                       # friccion: va con la plataforma

    def contacto_armado(self, t):
        return -self.r[2] - self.alt_patas <= Z_PLAT + self.z_plat(t) + 0.005

    def actitud(self):
        """Actitud real (la de la camara)."""
        return np.array([self.ang[0], self.ang[1], 0.0])

    def actitud_reportada(self):
        """Actitud que publica el autopiloto (con el sesgo de nivel)."""
        return np.array([self.ang[0] + self.sesgo[0], self.ang[1] + self.sesgo[1], 0.0])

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
                att_rep = self.actitud_reportada()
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
                x[5] *= self.sens.get("escala_vz", 1.0)   # vz del EKF con error de escala
                if self.sens["cuant_vz"] > 0:            # GLOBAL_POSITION_INT.vz: entero en cm/s
                    q = self.sens["cuant_vz"]
                    x[5] = round(x[5] / q) * q
                t_ent = self.retraso.liberar(t) if self.retraso is not None else t + 0.010
                # barometro (SCALED_PRESSURE): altura real + la misma deriva + ruido; la
                # vibracion y la varianza del EKF son las del F450 sobre espuma
                extra = dict(baro=-r[2] + self.deriva_z + self.rng.normal(0, 0.05),
                             vib=18.0 + self.rng.normal(0, 3.0), clip=0, var=0.02)
                self.telem_pend.append((t_ent, t, x, att_rep, extra))
            while self.telem_pend and self.telem_pend[0][0] <= t and veh is not None:
                _, tm, x, at, extra = self.telem_pend.popleft()
                veh.publicar(tm - OFF_BOOT, x, at, extra)
            r_ext = self.sens.get("retardo_cam_extra", 0.0)
            if r_ext > 0:                                  # pose vieja con el sello de ahora
                self.hist_pose.append((t, r, att))
                while len(self.hist_pose) > 1 and self.hist_pose[1][0] <= t - r_ext:
                    self.hist_pose.popleft()
            if t - t_img >= 1.0 / 30.0 - 1e-9:            # camara 30 Hz
                t_img = t
                t_r = t
                if r_ext > 0:
                    t_r, r, att = self.hist_pose[0]
                # vibracion: la camara se mueve respecto a la actitud reportada (ruido blanco
                # por cuadro)
                att_img = att + (np.append(self.rng_vib.normal(0.0, self.vibracion, 2), 0.0)
                                 if self.vibracion > 0 else 0.0)
                gris = self.render(t_r, r, att_img)
                if self.tapar and self.t_script is not None and \
                        self.tapar[0] <= t - self.t_script < self.tapar[0] + self.tapar[1]:
                    gris = np.full_like(gris, 95)          # camara tapada: sin pad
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
        """Marco de Gazebo, como EntradasGazebo: x = Este, y = Norte, z arriba. Solo metricas."""
        with m.lock:
            t, r, v = m.t, m.r.copy(), m.v.copy()
        pN, pE, vN, vE = m.xy_plat(t)
        return {"plat_z": m.z_plat(t), "plat_vz": m.vz_plat(t),
                "plat_x": pE, "plat_y": pN, "plat_vx": vE, "plat_vy": vN,
                "dron": np.array([r[1], r[0], -r[2]]), "dron_v": np.array([v[1], v[0], -v[2]])}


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

    def cambiar_modo(self, num):
        """Modo del piloto (ALT_HOLD con las palancas al centro): nivelado y sin subir ni
        bajar. Despues del traspaso el mundo sigue: se puede medir la deriva."""
        with self.m.lock:
            self.m.modo = num
        if num == apf.MODOS["LAND"]:
            self.desarmar_forzado()
        elif num != apf.GUIDED:
            self.m.comando("att", (0.0, 0.0, 0.5))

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
                sensores=None, arrastre=0.0, sesgo_nivel=(0.0, 0.0), vibracion=0.0, tapar=None,
                anillo=False):
    """Una corrida completa. Devuelve la fila de resumen.csv."""
    if "--un-intento" not in argv_script:
        argv_script = list(argv_script) + ["--un-intento"]   # una corrida = un intento
    a = apf.argumentos(argv_script)
    apf.configurar_modelo(a, avisar=False)        # --modelo f450: camara y geometria del F450
    a.semilla_perdida = semilla + 7
    apf.DetectorPad = _DETECTOR_ORIGINAL
    if anillo:
        # como real/aterrizaje_f450.py en el dron: DetectorAnillo con el layout medido y el
        # centro del ID 2 de ese layout (el de la textura)
        from detector_anillo import DetectorAnillo, cargar_layout
        a.centro_chico = [float(x) for x in cargar_layout(LAYOUT_ANILLO)[2][:, :2].mean(axis=0)]

        def fabrica(*args, **kw):
            return DetectorAnillo(*args, layout_ruta=LAYOUT_ANILLO, **kw)
        apf.DetectorPad = fabrica
    if REALISMO_B5:                  # escala por marcador estimada en vuelo (realismo_b5.py)
        import realismo_b5
        apf.DetectorPad = realismo_b5.envolver_detector(apf.DetectorPad, semilla + 5)
    if not any(x.startswith("--logdir") for x in argv_script):
        a.logdir = os.path.join(RAIZ, "logs_offline")
    rng = np.random.default_rng(semilla)
    r0 = (rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), -2.0)
    mundo = Mundo(perfil_args, rtf=rtf, semilla=semilla, r0=r0, viento=viento,
                  tau_ang=tau_ang, ruido_z=ruido_z, kv_z=kv_z, tau_z=tau_z, sensores=sensores,
                  arrastre=arrastre, sesgo_nivel=sesgo_nivel, vibracion=vibracion, tapar=tapar,
                  modelo=a.modelo, anillo=anillo)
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
    if True:
        # como el piloto (10 nov 2026; desde el 16 nov tambien sin zigzag): la secuencia se
        # activa con el pad centrado, asi que el dron empieza sobre el pad (+-15 cm) y quieto,
        # no donde quedo hace t_inicio s (sin zigzag llegaba a ~30 cm, en el borde de la imagen)
        with mundo.lock:
            pN, pE, _, _ = mundo.xy_plat(mundo.t)
            mundo.r[:2] = (pN + rng.uniform(-0.15, 0.15), pE + rng.uniform(-0.15, 0.15))
            mundo.v[:2] = 0.0
            # el lazo de posicion del modo previo debe sostener esta posicion, no la de antes
            # (16 nov: sin esto el dron volaba de regreso a su punto inicial, a >1 m del pad)
            mundo.hold = mundo.r.copy()
            if mundo.cmd[0] == "pos":
                mundo.cmd = ("pos", mundo.hold.copy())
    fuente = "vz" if a.fuente_z == "vz" else "local"
    ent, veh = EntradasMock(mundo), VehiculoMock(mundo, fuente)
    mundo.t_script = ent.t_sim()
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


# Matriz X-Y (8 nov 2026, README seccion 12): zigzag de la plataforma, con y sin
# oscilacion vertical, para cada salida con el estimador X-Y nuevo y con el anterior (cv). Usa el tamano
# por defecto del zigzag (1.60 x 0.90 m desde el 9 nov); la campana del README 12.4 fue con
# 0.60 x 0.30 m: agregar --xy-largo 0.60 --xy-ancho 0.30 para repetirla
PLATAFORMAS_XY = [
    ("zigzag 0.10 m/s, z quieta", ["--amp", "0", "--xy", "zigzag", "--xy-vel", "0.10"], 0.0),
    ("zigzag 0.10 m/s + z 0.2 Hz", ["--freq", "0.2", "--xy", "zigzag", "--xy-vel", "0.10"], 0.2),
    ("zigzag 0.10 m/s + z 0.3 Hz", ["--freq", "0.3", "--xy", "zigzag", "--xy-vel", "0.10"], 0.3),
    ("zigzag 0.15 m/s, z quieta", ["--amp", "0", "--xy", "zigzag", "--xy-vel", "0.15"], 0.0),
]
SALIDAS_XY = [
    ("actitud", ["--salida", "actitud", "--fuente-z", "vz"], ("rel", "cv")),
    ("actitud wn 1.2", ["--salida", "actitud", "--fuente-z", "vz", "--wn-xy", "1.2"], ("rel",)),
    ("velacc", ["--salida", "velacc"], ("ca", "cv")),
]
CAMPANA_XY = []
for _np, _pa, _f in PLATAFORMAS_XY:
    for _ns, _sa, _ests in SALIDAS_XY:
        for _e in _ests:
            CAMPANA_XY.append((f"{_np} | {_ns} {_e}", _pa,
                               _sa + ["--estimador-xy", _e, "--freq", str(_f), "--sync"]))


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
    ap.add_argument("--retardo-z-extra", type=float, default=0.0,
                    help="salida actitud: retardo extra solo del empuje [s] (F450, vuelos del 23 nov: "
                         "retardo total ~0.34 s y constante ~0.3 s -> --retardo-z-extra 0.2 "
                         "--kv-z 3.3 --tau-z 0.05)")
    ap.add_argument("--escala-vz", type=float, default=1.0,
                    help="vz publicada = esto x vz real (F450, 23 nov: la camara ve 0.83-0.98 del "
                         "movimiento que integra la vz del EKF -> ~1.12)")
    ap.add_argument("--retardo-cam-extra", type=float, default=0.0,
                    help="la imagen muestra la pose de hace esto [s] con el sello de ahora (F450, "
                         "23 nov: la camara va ~0.08 s detras de la vz del EKF)")
    ap.add_argument("--telem-hz", type=float, default=50.0,
                    help="tasa de la telemetria del autopiloto (F450 por MAVProxy: 4 Hz)")
    ap.add_argument("--viento", type=float, default=0.03,
                    help="desv. de las rafagas [m/s^2] (0 = sin viento, como Gazebo)")
    ap.add_argument("--filtro", default="",
                    help="con --campana o --campana-xy, correr solo las condiciones que contengan este texto")
    ap.add_argument("--campana-xy", action="store_true",
                    help="matriz X-Y: zigzag con y sin oscilacion vertical, salidas actitud y velacc, "
                         "estimador X-Y nuevo contra cv")
    ap.add_argument("--vibracion", type=float, default=0.0,
                    help="sd de la actitud de la camara respecto a la reportada, por cuadro [grados] "
                         "(vibracion; F450 sin medir, 0.3-0.5 es razonable)")
    ap.add_argument("--tapar", type=float, nargs=2, default=None, metavar=("INICIO", "DURACION"),
                    help="tapa la camara DURACION s, INICIO s (simulados) despues de que arranca el script de control")
    ap.add_argument("--arrastre", type=float, default=0.0,
                    help="arrastre aerodinamico lineal del dron [1/s] (F450: ~0.1-0.3, sin medir)")
    ap.add_argument("--sesgo-nivel", type=float, nargs=2, default=[0.0, 0.0], metavar=("ROLL", "PITCH"),
                    help="sesgo de nivel del IMU [grados]: actitud reportada - real")
    ap.add_argument("--realismo", choices=("b4", "b5"), default="b4",
                    help="b5: modelos recalibrados con los vuelos del 23-24 nov (scripts/realismo_b5.py): "
                         "retencion de telemetria medida, perturbacion 0.09 m/s^2 con 0.2 s de correlacion "
                         "y respuesta vertical del vuelo (salvo que se den --kv-z/--tau-z/--retardo-z-extra)")
    ap.add_argument("--anillo", action="store_true",
                    help="pad real con el anillo de IDs 10-17 (layout medido) y el detector del dron "
                         "(real/detector_anillo.py), como real/aterrizaje_f450.py en el F450")
    args = ap.parse_args(propios)
    sensores = dict(SENSORES_F450) if args.sensores_f450 else {}
    sensores["telem_hz"] = args.telem_hz
    sensores["retraso_f450"] = args.retraso_f450
    sensores["retardo_act"] = args.retardo_act
    sensores["falla_vz"] = args.falla_vz
    sensores["retardo_z_extra"] = args.retardo_z_extra
    sensores["escala_vz"] = args.escala_vz
    sensores["retardo_cam_extra"] = args.retardo_cam_extra
    if args.perturbacion_f450:
        sensores.update(PERTURBACION_F450)
    if args.realismo == "b5":
        global REALISMO_B5
        REALISMO_B5 = True
        import realismo_b5
        realismo_b5.instalar(apf, vertical=False)       # retencion de telemetria del vuelo
        if args.perturbacion_f450:
            sensores.update(pert_xy=realismo_b5.PERTURBACION["sd"], pert_tau=realismo_b5.PERTURBACION["tau"],
                            sesgo_xy=realismo_b5.PERTURBACION["sesgo"])
        for k, v in VERTICAL_B5.items():
            if getattr(args, k) == ap.get_default(k):
                setattr(args, k, v)
                sensores[k] = v
    if args.actitud_f450:
        args.tau_ang = ACTITUD_F450["tau_ang"]
        sensores["retardo_act"] = ACTITUD_F450["retardo_act"]
    if args.sensores_f450:
        args.ruido_z = RUIDO_Z_F450

    trabajos = []
    if args.campana_xy:
        for nombre, pa, sa in CAMPANA_XY:
            if args.filtro and args.filtro not in nombre:
                continue
            trabajos.append((nombre, perfil_desde(pa), sa + ["--etiqueta", nombre] + script))
    elif args.campana:
        for nombre, pa, sa in CAMPANA:
            if args.filtro and args.filtro not in nombre:
                continue
            trabajos.append((nombre, perfil_desde(pa), sa + ["--etiqueta", nombre] + script))
    else:
        nombre = " ".join(script) or "por defecto"
        trabajos.append((nombre, args, script))

    print(f"{'condicion':45s} rep resultado   t[s]  e_xy[cm] v_rel[m/s] vz_plat  RMS_h[cm] espera[s]"
          f"  RMS_xy[cm] v_xy[m/s] abortos")
    for nombre, pa, sa in trabajos:
        for rep in range(args.repeticiones):
            semilla = args.semilla_base + 1000 * rep + zlib.crc32(nombre.encode()) % 997
            fila = una_corrida(pa, sa, rtf=args.rtf, semilla=semilla,
                               silencioso=not args.verbose, viento=args.viento,
                               tau_ang=args.tau_ang, ruido_z=args.ruido_z,
                               kv_z=args.kv_z, tau_z=args.tau_z, sensores=sensores,
                               arrastre=args.arrastre, sesgo_nivel=args.sesgo_nivel,
                               vibracion=args.vibracion, tapar=args.tapar, anillo=args.anillo)
            if fila is None:
                print(f"{nombre:45s} {rep:3d} (sin resultado)")
                continue
            g = lambda k, f=1.0: (f"{float(fila[k]) * f:8.2f}" if fila.get(k) not in (None, "") # noqa
                                  else "     -  ")
            print(f"{nombre:45s} {rep:3d} {fila['resultado']:10s} {g('t_aterrizaje')} "
                  f"{g('e_xy_real', 100)} {g('v_rel_real')}   {g('vz_plat_real')} "
                  f"{g('rms_h', 100)} {g('t_espera_sync')}   {g('rms_xy_real', 100)}  "
                  f"{g('v_rel_xy_real')}  {fila.get('abortos', '')}", flush=True)


if __name__ == "__main__":
    main()
