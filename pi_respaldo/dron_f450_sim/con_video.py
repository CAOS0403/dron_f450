#!/usr/bin/env python3
"""
Corre un script de dron_f450_sim (prueba_camara.py o aterrizaje_real.py) y, al mismo
tiempo, sirve el video de la camara en vivo:  http://10.42.0.1:8000  (Wi-Fi dron-pi)
                                              http://192.168.137.242:8000  (cable)

No cambia los scripts de Alberto: antes de correrlos reemplaza EntradasPi y DetectorPad
por versiones que, ademas de lo normal, guardan el ultimo cuadro y la ultima deteccion.
El video va a 10 cuadros/s, en 640x400, con:
  - el tiempo desde el primer cuadro (para seguir el guion de cada prueba),
  - las esquinas del marcador detectado, su ID, lado en px y la posicion
    adelante / derecha / abajo (la misma que imprime prueba_camara.py),
  - flechas de hacia donde cree el programa que quedan la NARIZ y la DERECHA del dron
    (sale de "arriba_imagen" en config_dron.json).

Uso:
  python3 con_video.py real/prueba_camara.py --segundos 60
  VIDEO_TITULO="B3 0.30 m" python3 con_video.py real/prueba_camara.py --segundos 10
  python3 con_video.py real/aterrizaje_real.py --freq 0 --mav udpin:127.0.0.1:14552
Variables: VIDEO_PUERTO (8000), VIDEO_TITULO, PAQUETE (~/dron_f450_sim).
"""
import os
import runpy
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAQ = os.path.expanduser(os.environ.get("PAQUETE", "~/dron_f450_sim"))
sys.path.insert(0, os.path.join(PAQ, "real"))
sys.path.insert(0, os.path.join(PAQ, "scripts"))

import cv2                # noqa: E402
import numpy as np        # noqa: E402
import vision_pad         # noqa: E402
import entradas_pi        # noqa: E402

PUERTO = int(os.environ.get("VIDEO_PUERTO", "8000"))
ARCHIVO = os.environ.get("VIDEO_ARCHIVO")      # si existe, deja los cuadros ahi para visor_video.py
TITULO = os.environ.get("VIDEO_TITULO", "")
ESCALA = 0.5
estado = {"gris": None, "dets": [], "t_det": 0.0, "t0": None, "jpg": None, "fps": 0.0}
lock = threading.Lock()


class DetectorVideo(vision_pad.DetectorPad):
    def detectar(self, gris):
        dets = super().detectar(gris)
        with lock:
            estado["dets"] = dets
            estado["t_det"] = time.monotonic()
        return dets


class EntradasVideo(entradas_pi.EntradasPi):
    def ultima_imagen(self):
        r = super().ultima_imagen()
        if r[2] is not None:
            with lock:
                estado["gris"] = r[2]
                if estado["t0"] is None:
                    estado["t0"] = time.monotonic()
        return r


# reemplazar ANTES de que el script los importe (from ... import ... toma el atributo del modulo)
vision_pad.DetectorPad = DetectorVideo
entradas_pi.EntradasPi = EntradasVideo


def geometria():
    try:
        cfg = entradas_pi.cargar_config(os.path.join(PAQ, "real", "config_dron.json"))
        R, t, _ = entradas_pi.geometria(cfg)
        return R, t, cfg["camara"].get("arriba_imagen", "adelante")
    except Exception as e:
        print("con_video: sin geometria:", e)
        return np.eye(3), np.zeros(3), "?"


def dibujar(R_cam, t_cam, arriba):
    with lock:
        gris, dets, t_det, t0 = estado["gris"], list(estado["dets"]), estado["t_det"], estado["t0"]
    if gris is None:
        return None
    h, w = gris.shape[:2]
    img = cv2.cvtColor(cv2.resize(gris, (int(w * ESCALA), int(h * ESCALA))), cv2.COLOR_GRAY2BGR)
    H, W = img.shape[:2]
    c = (W // 2, H // 2)
    cv2.drawMarker(img, c, (0, 255, 255), cv2.MARKER_CROSS, 30, 1)
    # ejes del dron en la imagen: columna de R_cam^T (FRD -> camara), componentes x,y de la imagen
    for eje, nombre, color in ((0, "NARIZ", (0, 0, 255)), (1, "DERECHA", (0, 200, 0))):
        v = R_cam.T @ np.eye(3)[eje]
        p = (int(c[0] + 70 * v[0]), int(c[1] + 70 * v[1]))
        cv2.arrowedLine(img, c, p, color, 2, tipLength=0.2)
        cv2.putText(img, nombre, (p[0] + 4, p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    ahora = time.monotonic()
    t = 0.0 if t0 is None else ahora - t0
    cv2.rectangle(img, (0, 0), (W, 30), (0, 0, 0), -1)
    cv2.putText(img, f"t = {t:5.1f} s   {TITULO}   (arriba_imagen = {arriba})", (8, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    if dets and ahora - t_det < 0.3:
        for k, d in enumerate(dets):
            pts = (d["esquinas"] * ESCALA).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (0, 255, 0) if k == 0 else (255, 160, 0), 2)
            cv2.circle(img, tuple(pts[0, 0]), 4, (0, 0, 255), -1)     # esquina 0 del marcador
        d = dets[0]
        frd = R_cam @ d["punto_cv"] + t_cam
        txt = (f"ID {d['id']} ({d['lado_px']:.0f} px)  adelante {frd[0] * 100:+.1f}  "
               f"derecha {frd[1] * 100:+.1f}  abajo {frd[2] * 100:.1f} cm")
        col = (0, 255, 0)
    else:
        txt, col = "SIN PAD", (0, 0, 255)
    cv2.rectangle(img, (0, H - 30), (W, H), (0, 0, 0), -1)
    cv2.putText(img, txt, (8, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return jpg.tobytes() if ok else None


def codificador():
    R_cam, t_cam, arriba = geometria()
    while True:
        try:
            j = dibujar(R_cam, t_cam, arriba)
            if j is not None:
                with lock:
                    estado["jpg"] = j
                if ARCHIVO:
                    tmp = ARCHIVO + ".tmp"
                    with open(tmp, "wb") as f:
                        f.write(j)
                    os.replace(tmp, ARCHIVO)
        except Exception as e:
            print("con_video:", e)
        time.sleep(0.1)


PAGINA = b"""<!doctype html><html><head><meta charset="utf-8"><title>Camara F450</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:1280px;image-rendering:auto}</style></head>
<body><img src="/stream"><p>Si el video se congela, recarga la pagina. Solo hay video mientras corre una prueba.</p></body></html>"""


class Manejador(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            ult = None
            try:
                while True:
                    with lock:
                        j = estado["jpg"]
                    if j is not None and j is not ult:
                        ult = j
                        self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        else:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(PAGINA)

    def log_message(self, *a):
        pass


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    if ARCHIVO:   # el visor (visor_video.py) sirve la pagina; aqui solo se generan los cuadros
        threading.Thread(target=codificador, daemon=True).start()
        print(f"Video: cuadros en {ARCHIVO} (pagina en http://10.42.0.1:{PUERTO})", flush=True)
    else:
        try:
            srv = ThreadingHTTPServer(("0.0.0.0", PUERTO), Manejador)
            srv.daemon_threads = True
            threading.Thread(target=srv.serve_forever, daemon=True).start()
            threading.Thread(target=codificador, daemon=True).start()
            print(f"Video en vivo: http://10.42.0.1:{PUERTO}  (cable: http://192.168.137.242:{PUERTO})", flush=True)
        except OSError as e:
            print(f"con_video: no pude abrir el puerto {PUERTO} ({e}); sigo sin video", flush=True)
    script = sys.argv[1]
    sys.argv = [script] + sys.argv[2:]
    runpy.run_path(script, run_name="__main__")


if __name__ == "__main__":
    main()
