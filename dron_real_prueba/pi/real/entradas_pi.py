#!/usr/bin/env python3
"""
Entradas del dron real para aterrizaje_pd_ff.py: camara de la Raspberry Pi 5,
reloj y configuracion. Misma interfaz que EntradasGazebo (t_sim, ultima_imagen,
verdad), asi que la clase Aterrizaje no cambia.

  - Camara: Inno-Maker CAM-OV9281 (mono, global shutter) por CSI con picamera2.
    Se lee siempre el cuadro MAS RECIENTE (2 bufferes, sin cola) y se fecha con el
    timestamp del sensor, llevado al reloj monotonico de la Pi. La latencia
    (llegada - exposicion) se mide en cada cuadro.
  - Reloj: time.monotonic(). El reloj del Pixhawk se sincroniza con este en
    Vehiculo (SincroTiempo).
  - verdad(): None (las metricas reales salen del motion capture, aparte).

NO PROBADO EN EL HARDWARE desde aqui: correr primero real/prueba_camara.py.
"""
import json
import os
import threading
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))


# ==========================================================================
# Configuracion y calibracion
# ==========================================================================
def cargar_config(ruta):
    with open(ruta) as f:
        cfg = json.load(f)

    def limpiar(x):          # quita las claves "_nota..." del JSON
        if isinstance(x, dict):
            return {k: limpiar(v) for k, v in x.items() if not k.startswith("_")}
        return x
    return limpiar(cfg)


def _buscar(dic, nombres):
    for n in nombres:
        if n in dic:
            return np.asarray(dic[n], float)
    return None


def cargar_calibracion(cfg_cam, base=AQUI):
    """Devuelve (K, dist) para la resolucion de captura.

    Lee cfg_cam["calibracion"] si existe: .npz (np.savez), .yaml/.yml/.xml
    (cv2.FileStorage) o .json. Nombres aceptados: camera_matrix / mtx / K y
    dist_coeffs / dist / D / distortion_coefficients. Si no hay archivo, usa
    cfg_cam["K"] y cfg_cam["dist"]. Si la calibracion se hizo a otra resolucion
    (cfg_cam["resolucion_calibracion"]), escala K."""
    K = dist = None
    ruta = cfg_cam.get("calibracion")
    if ruta:
        ruta = ruta if os.path.isabs(ruta) else os.path.join(base, ruta)
        ext = os.path.splitext(ruta)[1].lower()
        if ext == ".npz":
            d = dict(np.load(ruta))
            K = _buscar(d, ["camera_matrix", "mtx", "K", "cameraMatrix"])
            dist = _buscar(d, ["dist_coeffs", "dist", "D", "distCoeffs", "distortion_coefficients"])
        elif ext in (".yaml", ".yml", ".xml"):
            import cv2
            fs = cv2.FileStorage(ruta, cv2.FILE_STORAGE_READ)
            for n in ["camera_matrix", "K", "mtx", "cameraMatrix"]:
                m = fs.getNode(n).mat()
                if m is not None:
                    K = m
                    break
            for n in ["distortion_coefficients", "dist_coeffs", "D", "dist", "distCoeffs"]:
                m = fs.getNode(n).mat()
                if m is not None:
                    dist = m
                    break
            fs.release()
        elif ext == ".json":
            with open(ruta) as f:
                d = json.load(f)
            K = _buscar(d, ["camera_matrix", "mtx", "K", "cameraMatrix"])
            dist = _buscar(d, ["dist_coeffs", "dist", "D", "distCoeffs", "distortion_coefficients"])
        if K is None:
            raise SystemExit(f"No encontre la matriz de la camara en {ruta}")
    if K is None:
        K = np.asarray(cfg_cam["K"], float)
    if dist is None:
        dist = np.asarray(cfg_cam.get("dist", [0, 0, 0, 0, 0]), float)
    K = np.asarray(K, float).reshape(3, 3).copy()
    res_cal = cfg_cam.get("resolucion_calibracion")
    if res_cal:
        sx = cfg_cam["ancho"] / float(res_cal[0])
        sy = cfg_cam["alto"] / float(res_cal[1])
        if abs(sx - 1) > 1e-6 or abs(sy - 1) > 1e-6:
            K[0, :] *= sx
            K[1, :] *= sy
    return K, np.asarray(dist, float).ravel()


def geometria(cfg):
    """R_cam (FRD <- camara), t_cam [m, FRD] y altura de las patas desde la config."""
    import aterrizaje_pd_ff as apf
    cam = cfg["camara"]
    if cam.get("R_cam") is not None:
        R = np.asarray(cam["R_cam"], float)
    else:
        R = apf.R_camara(cam.get("arriba_imagen", "adelante"))
    t = np.asarray(cam.get("t_cam_m", [0.0, 0.0, 0.0]), float)
    return R, t, float(cfg["dron"]["alt_patas_m"])


# ==========================================================================
# Camara
# ==========================================================================
class EntradasPi:
    """Camara de la Pi con la interfaz de EntradasGazebo."""

    def __init__(self, cfg_cam):
        from picamera2 import Picamera2
        self.cfg = cfg_cam
        self.ancho, self.alto = int(cfg_cam["ancho"]), int(cfg_cam["alto"])
        self.formato = cfg_cam.get("formato", "YUV420")
        fps = float(cfg_cam.get("fps", 60))
        controles = {"FrameDurationLimits": (int(1e6 / fps), int(1e6 / fps))}
        if cfg_cam.get("exposicion_us"):
            controles["ExposureTime"] = int(cfg_cam["exposicion_us"])
            controles["AeEnable"] = False
        if cfg_cam.get("ganancia"):
            controles["AnalogueGain"] = float(cfg_cam["ganancia"])
        self.exp_s = float(cfg_cam.get("exposicion_us") or 0) * 1e-6
        self.cam = Picamera2()
        conf = self.cam.create_video_configuration(
            main={"size": (self.ancho, self.alto), "format": self.formato},
            buffer_count=2, queue=False, controls=controles)
        self.cam.configure(conf)
        self.cam.start()
        self.lock = threading.Lock()
        self._img = (0, None, None)
        self._base_ts = None            # 'mono', 'boot' o 'llegada'
        self.latencias = []
        self.vivo = True
        self.hilo = threading.Thread(target=self._captura, daemon=True)
        self.hilo.start()

    # reloj de todo el sistema (el Pixhawk se sincroniza con este)
    @staticmethod
    def t_sim():
        return time.monotonic()

    def _a_monotonico(self, ts_ns, llegada):
        """Timestamp del sensor -> reloj monotonico [s]. libcamera lo da en ns desde el
        arranque; segun la version es CLOCK_MONOTONIC o CLOCK_BOOTTIME: se elige el que
        quede a menos de 1 s de la llegada. Si ninguno, se usa la llegada."""
        if ts_ns is None:
            return llegada
        ts = ts_ns * 1e-9
        if self._base_ts is None:
            boot = time.clock_gettime(time.CLOCK_BOOTTIME)
            if 0 <= llegada - ts < 1.0:
                self._base_ts = "mono"
            elif 0 <= boot - ts < 1.0:
                self._base_ts = "boot"
            else:
                self._base_ts = "llegada"
            print(f"Camara: timestamp del sensor en base '{self._base_ts}'")
        if self._base_ts == "mono":
            return ts
        if self._base_ts == "boot":
            return ts - (time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic())
        return llegada

    def _a_gris(self, arr):
        if arr.ndim == 2:
            return np.ascontiguousarray(arr[:self.alto, :self.ancho])   # YUV420: plano Y
        if arr.shape[2] >= 3:
            return np.ascontiguousarray(arr[..., 1])                    # mono en RGB: un canal
        return np.ascontiguousarray(arr[..., 0])

    def _captura(self):
        n = 0
        while self.vivo:
            try:
                req = self.cam.capture_request()
            except Exception as e:
                print("Camara:", e)
                time.sleep(0.05)
                continue
            try:
                llegada = time.monotonic()
                md = req.get_metadata()
                arr = req.make_array("main")
            finally:
                req.release()
            t_img = self._a_monotonico(md.get("SensorTimestamp"), llegada) + 0.5 * self.exp_s
            gris = self._a_gris(arr)
            n += 1
            self.latencias.append(llegada - t_img)
            if len(self.latencias) > 600:
                self.latencias = self.latencias[-300:]
            with self.lock:
                self._img = (n, t_img, gris)

    def ultima_imagen(self):
        with self.lock:
            return self._img

    def verdad(self):
        return None

    def latencia(self):
        """(mediana, p95) de llegada - exposicion [s]."""
        if not self.latencias:
            return float("nan"), float("nan")
        x = np.array(self.latencias)
        return float(np.median(x)), float(np.percentile(x, 95))

    def cerrar(self):
        self.vivo = False
        try:
            self.cam.stop()
        except Exception:
            pass
