#!/usr/bin/env python3
"""
Video MJPEG para ver la camara por la Wi-Fi mientras corre el control de la simulacion.

La OV9281 la usa un solo proceso: mientras corre aterrizaje_f450.py (o prueba_camara_f450.py)
stream_vuelo esta parado. Este modulo da el mismo video que stream_vuelo / aterrizar.py, en la
misma direccion: http://10.42.0.1:8000 (Wi-Fi dron-pi) o http://192.168.137.242:8000 (cable).

  - Se engancha al detector: con cada cuadro que el control ya proceso, a lo mas ~12 veces por
    segundo, reduce la imagen a 640x400 y dibuja los marcadores y el centro del pad. La
    compresion JPEG se hace en el hilo del servidor, no en el de la vision.
  - Arriba muestra la ultima linea de estado de la consola (fase, ID, altura estimada).
  - Cualquier error del video se ignora: nunca detiene ni frena la vision del control.

Agregado para el F450 (20 nov 2026); no modifica ningun archivo del paquete.
"""
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

ANCHO, ALTO = 640, 400


class ServidorVideo:
    def __init__(self, puerto=8000, fps=12.0):
        self.dt = 1.0 / fps
        self._img = None
        self._n = 0
        self._lock = threading.Lock()
        self._t_ult = 0.0
        self.estado = ""                 # ultima linea de estado de la consola
        self.modo = ""
        self.nariz = None                # direccion de la nariz del dron en la imagen (unitaria)
        srv = self

        class Manejador(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path not in ("/", "/video"):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                visto = -1
                try:
                    while True:
                        with srv._lock:
                            img, n = srv._img, srv._n
                        if img is not None and n != visto:
                            visto = n
                            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                            if ok:
                                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                                                 + jpg.tobytes() + b"\r\n")
                        time.sleep(srv.dt)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def log_message(self, *_):
                pass

        self.httpd = ThreadingHTTPServer(("0.0.0.0", puerto), Manejador)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        print(f"VIDEO: http://10.42.0.1:{puerto} (Wi-Fi dron-pi) o http://192.168.137.242:{puerto} (cable), "
              f"{ANCHO}x{ALTO} a {fps:.0f} fps", flush=True)

    def poner_nariz(self, R_cam):
        """R_cam (FRD <- camara, de config: arriba_imagen). La nariz (1, 0, 0) del dron vista en la
        imagen es R_cam^T [1, 0, 0]: x a la derecha, y hacia abajo de la imagen."""
        d = np.asarray(R_cam, float).T @ np.array([1.0, 0.0, 0.0])
        n = float(np.hypot(d[0], d[1]))
        self.nariz = None if n < 1e-6 else (d[0] / n, d[1] / n)

    # ---- llamado desde el hilo de vision (debe ser barato) ----
    def ofrecer(self, gris, dets):
        ahora = time.monotonic()
        if ahora - self._t_ult < self.dt:
            return
        self._t_ult = ahora
        try:
            img = self._dibujar(gris, dets)
        except Exception:                # el video nunca debe afectar al control
            return
        with self._lock:
            self._img = img
            self._n += 1

    def _dibujar(self, gris, dets):
        h, w = gris.shape[:2]
        s = ANCHO / float(w)
        v = cv2.cvtColor(cv2.resize(gris, (ANCHO, int(round(h * s))), interpolation=cv2.INTER_AREA),
                         cv2.COLOR_GRAY2BGR)
        lineas = []
        if dets:
            for k, d in enumerate(dets):
                c = np.asarray(d.get("esquinas"), float).reshape(-1, 2) * s
                color = (0, 255, 0) if k == 0 else (0, 160, 255)
                if len(c) == 4:
                    cv2.polylines(v, [np.round(c).astype(np.int32)], True, color, 2)
                    cv2.putText(v, str(d["id"]), tuple(np.round(c[0]).astype(int)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            d = dets[0]
            c = np.asarray(d["esquinas"], float).reshape(-1, 2).mean(0) * s
            p = tuple(np.round(c).astype(int))
            cv2.drawMarker(v, p, (0, 0, 255), cv2.MARKER_CROSS, 28, 2)
            t = np.asarray(d["punto_cv"], float).ravel()
            usados = d.get("ids_usados")
            txt = f"ID {d['id']}" if not usados else f"pad con {len(usados)} marcadores {sorted(usados)}"
            lineas.append(f"{txt}  lente-pad {t[2]:.2f} m  ({d['lado_px']:.0f} px)")
        else:
            lineas.append("SIN PAD")
        cx, cy = ANCHO // 2, v.shape[0] // 2
        cv2.drawMarker(v, (cx, cy), (255, 255, 255), cv2.MARKER_TILTED_CROSS, 14, 1)
        if self.nariz is not None:      # flecha del centro hacia la nariz del dron
            L = 0.4 * min(ANCHO, v.shape[0])
            fin = (int(round(cx + L * self.nariz[0])), int(round(cy + L * self.nariz[1])))
            cv2.arrowedLine(v, (cx, cy), fin, (0, 0, 0), 6, cv2.LINE_AA, tipLength=0.18)
            cv2.arrowedLine(v, (cx, cy), fin, (0, 255, 255), 3, cv2.LINE_AA, tipLength=0.18)
            tx = (int(fin[0] + 14 * self.nariz[0]) - 28, int(fin[1] + 18 * self.nariz[1]) + 6)
            tx = (min(max(tx[0], 4), ANCHO - 70), min(max(tx[1], 16), v.shape[0] - 6))
            cv2.putText(v, "NARIZ", tx, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(v, "NARIZ", tx, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        if self.modo:
            lineas.append(self.modo)
        if self.estado:
            lineas.append(self.estado[:70])
        for i, t in enumerate(lineas):
            y = 22 + 22 * i
            cv2.putText(v, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
            cv2.putText(v, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        return v


def con_video(fabrica, video):
    """Envuelve la clase/fabrica del detector: cada detectar() tambien alimenta el video."""
    def crear(*args, **kw):
        det = fabrica(*args, **kw)
        original = det.detectar

        def detectar(gris):
            dets = original(gris)
            video.ofrecer(gris, dets)
            return dets
        det.detectar = detectar
        return det
    return crear


class SalidaConEstado:
    """stdout que deja pasar todo y guarda la ultima linea de estado para el video."""

    def __init__(self, video, orig=None):
        self.video, self.orig, self._buf = video, orig or sys.stdout, ""

    def write(self, txt):
        self.orig.write(txt)
        try:
            self._buf += txt
            if "\n" in self._buf:
                *lineas, self._buf = self._buf.split("\n")
                for ln in lineas:
                    ln = ln.strip()
                    if ln.startswith("MODO:"):
                        self.video.modo = ln[5:].strip()
                    elif ln.startswith("[") or "CONTROL DEVUELTO" in ln or "ALTURA DEL EKF" in ln \
                            or "Pad detectado" in ln or ln.startswith("ID "):
                        self.video.estado = ln
                if len(self._buf) > 2000:
                    self._buf = ""
        except Exception:
            pass
        return len(txt)

    def flush(self):
        self.orig.flush()

    def __getattr__(self, n):
        return getattr(self.orig, n)


def arrancar(puerto=8000, fps=12.0):
    """ServidorVideo o None (si el puerto esta ocupado, se avisa y se sigue sin video)."""
    try:
        return ServidorVideo(puerto, fps)
    except OSError as e:
        print(f"AVISO: sin video en el puerto {puerto} ({e}). ¿Sigue corriendo stream_vuelo o aterrizar.py?",
              flush=True)
        return None
