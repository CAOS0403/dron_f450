#!/usr/bin/env python3
"""
Video de la camara con la telemetria encima, en vivo: http://10.42.0.1:8000 (Wi-Fi) o
http://192.168.137.242:8000 (cable). Solo lectura: no manda comandos al Pixhawk.

Muestra: armado/modo, bateria, sticks del radio (acelerador, roll, pitch, yaw), actitud medida
contra el objetivo de la Pixhawk (ATTITUDE_TARGET) y la salida a cada motor, dibujada en su lugar
(nariz = brazos rojos, arriba en el dibujo). Guarda un CSV a 20 Hz en ~/telemetria_vivo/.

Uso: python3 tele_vivo.py [--minutos 30] [--puerto 8000] [--sin-camara]
"""
import argparse
import csv
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from pymavlink import mavutil

PAQ = os.path.expanduser("~/dron_f450_sim")
sys.path.insert(0, os.path.join(PAQ, "real"))
sys.path.insert(0, os.path.join(PAQ, "scripts"))

lock = threading.Lock()
tel = {}
jpg = [None]
# salidas -> motor fisico (FRAME_TYPE 18, SERVO1..4_FUNCTION = 36/33/35/34)
MOTORES = {1: ("FL rojo cerca", -1, -1), 4: ("FR rojo lejos", 1, -1),
           2: ("RR blanco lejos", 1, 1), 3: ("RL blanco cerca", -1, 1)}


def q2e(q):
    w, x, y, z = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return math.degrees(r), math.degrees(p)


def mavlink_hilo():
    m = mavutil.mavlink_connection("udpin:127.0.0.1:14552", source_system=241, source_component=190)
    m.wait_heartbeat(timeout=30)
    for i, hz in ((30, 20), (83, 20), (65, 20), (36, 20), (1, 2)):
        m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, i, int(1e6 / hz), 0, 0, 0, 0, 0)
    while True:
        x = m.recv_match(blocking=True, timeout=1)
        if x is None or x.get_srcSystem() != 1:
            continue
        t = x.get_type()
        with lock:
            if t == "HEARTBEAT" and x.get_srcComponent() == 1:
                tel["armado"] = bool(x.base_mode & 128)
                tel["modo"] = mavutil.mode_mapping_acm.get(x.custom_mode, str(x.custom_mode))
            elif t == "ATTITUDE":
                tel["roll"], tel["pitch"] = math.degrees(x.roll), math.degrees(x.pitch)
            elif t == "ATTITUDE_TARGET":
                tel["obj_roll"], tel["obj_pitch"] = q2e(x.q)
            elif t == "RC_CHANNELS":
                tel["rc"] = [getattr(x, f"chan{c}_raw") for c in range(1, 7)]
            elif t == "SERVO_OUTPUT_RAW":
                tel["out"] = {i: getattr(x, f"servo{i}_raw") for i in range(1, 5)}
            elif t == "SYS_STATUS":
                tel["bat"] = x.voltage_battery / 1000
            elif t == "STATUSTEXT":
                tel["texto"] = (time.monotonic(), x.text)


def barra(img, x, y, w, h, frac, color):
    cv2.rectangle(img, (x, y), (x + w, y + h), (80, 80, 80), 1)
    cv2.rectangle(img, (x, y + h - int(h * max(0, min(1, frac)))), (x + w, y + h), color, -1)


def dibujar(base):
    with lock:
        d = dict(tel)
    img = base.copy()
    H, W = img.shape[:2]
    # panel izquierdo
    cv2.rectangle(img, (0, 0), (250, H), (0, 0, 0), -1)
    put = lambda s, y, c=(255, 255, 255), e=0.5: cv2.putText(img, s, (8, y), cv2.FONT_HERSHEY_SIMPLEX, e, c, 1)
    arm = d.get("armado")
    put(("ARMADO" if arm else "desarmado") + "  " + str(d.get("modo", "?")), 22,
        (0, 0, 255) if arm else (0, 220, 0), 0.6)
    put(f"bateria {d.get('bat', 0):.2f} V", 44)
    rc = d.get("rc", [0] * 6)
    put(f"acel {rc[2]}  roll {rc[0]}  pitch {rc[1]}", 70)
    put(f"yaw {rc[3]}  VrB {rc[5]}", 90)
    r, p = d.get("roll", 0), d.get("pitch", 0)
    orr, op = d.get("obj_roll", 0), d.get("obj_pitch", 0)
    put(f"roll  med {r:+5.1f}  obj {orr:+5.1f}", 118)
    put(f"pitch med {p:+5.1f}  obj {op:+5.1f}", 138, (0, 255, 255) if abs(p - op) > 3 else (255, 255, 255))
    put("pitch + = nariz arriba", 156, (170, 170, 170), 0.4)
    # motores en su lugar (nariz arriba)
    out = d.get("out", {})
    cx, cy = 125, 260
    cv2.line(img, (cx - 60, cy - 60), (cx + 60, cy + 60), (120, 120, 120), 2)
    cv2.line(img, (cx + 60, cy - 60), (cx - 60, cy + 60), (120, 120, 120), 2)
    cv2.arrowedLine(img, (cx, cy + 10), (cx, cy - 25), (0, 0, 255), 2, tipLength=0.4)
    put("NARIZ (rojos)", cy - 90, (0, 0, 255))
    adel = (out.get(1, 0) + out.get(4, 0)) / 2
    atras = (out.get(2, 0) + out.get(3, 0)) / 2
    for i, (nom, sx, sy) in MOTORES.items():
        v = out.get(i, 1000)
        x0, y0 = cx + sx * 70 - 12, cy + sy * 70 - 30
        color = (60, 60, 230) if sy < 0 else (230, 230, 230)
        barra(img, x0, y0, 24, 50, (v - 1000) / 1000, color)
        cv2.putText(img, str(v), (x0 - 6, y0 + 64), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    put(f"adelante-atras: {adel - atras:+.0f} us", cy + 120,
        (0, 255, 255) if abs(adel - atras) > 80 else (255, 255, 255))
    put("(- = atras empuja mas: baja la nariz)", cy + 138, (170, 170, 170), 0.4)
    tx = d.get("texto")
    if tx and time.monotonic() - tx[0] < 8:
        cv2.rectangle(img, (250, H - 26), (W, H), (0, 0, 0), -1)
        cv2.putText(img, tx[1][:70], (258, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    return img


def registrar(ruta):
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_mono", "armado", "acel", "roll_rc", "pitch_rc", "yaw_rc", "roll", "pitch",
                    "obj_roll", "obj_pitch", "FL", "FR", "RR", "RL", "bateria"])
        n = 0
        while True:
            with lock:
                d = dict(tel)
            rc, o = d.get("rc", [""] * 6), d.get("out", {})
            w.writerow([f"{time.monotonic():.3f}", int(bool(d.get("armado"))), rc[2], rc[0], rc[1], rc[3],
                        f"{d.get('roll', 0):.2f}", f"{d.get('pitch', 0):.2f}", f"{d.get('obj_roll', 0):.2f}",
                        f"{d.get('obj_pitch', 0):.2f}", o.get(1, ""), o.get(4, ""), o.get(2, ""), o.get(3, ""),
                        f"{d.get('bat', 0):.2f}"])
            n += 1
            if n % 20 == 0:
                f.flush()
                os.fsync(f.fileno())
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutos", type=float, default=30)
    ap.add_argument("--puerto", type=int, default=8000)
    ap.add_argument("--sin-camara", action="store_true")
    a = ap.parse_args()
    threading.Thread(target=mavlink_hilo, daemon=True).start()
    os.makedirs(os.path.expanduser("~/telemetria_vivo"), exist_ok=True)
    ruta = os.path.expanduser(time.strftime("~/telemetria_vivo/tele_%Y%m%d_%H%M%S.csv"))
    threading.Thread(target=registrar, args=(ruta,), daemon=True).start()
    ent = None
    if not a.sin_camara:
        try:
            from entradas_pi import EntradasPi, cargar_config
            ent = EntradasPi(cargar_config(os.path.join(PAQ, "real", "config_dron.json"))["camara"])
        except Exception as e:
            print("sin camara:", e, flush=True)

    def video():
        while True:
            if ent is not None:
                _, _, g = ent.ultima_imagen()
                base = (cv2.cvtColor(cv2.resize(g, (640, 400)), cv2.COLOR_GRAY2BGR) if g is not None
                        else np.zeros((400, 640, 3), np.uint8))
            else:
                base = np.zeros((400, 640, 3), np.uint8)
            ok, b = cv2.imencode(".jpg", dibujar(base), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with lock:
                    jpg[0] = b.tobytes()
            time.sleep(0.1)
    threading.Thread(target=video, daemon=True).start()

    pagina = (b"<!doctype html><html><head><meta charset='utf-8'><title>Telemetria F450</title>"
              b"<meta name='viewport' content='width=device-width,initial-scale=1'></head>"
              b"<body style='margin:0;background:#111'><img src='/stream' style='width:100%;max-width:1280px'>"
              b"</body></html>")

    class M(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/stream"):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=c")
                self.end_headers()
                ult = None
                try:
                    while True:
                        with lock:
                            j = jpg[0]
                        if j is not None and j is not ult:
                            ult = j
                            self.wfile.write(b"--c\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                        time.sleep(0.05)
                except OSError:
                    return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(pagina)

        def log_message(self, *x):
            pass

    srv = ThreadingHTTPServer(("0.0.0.0", a.puerto), M)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Telemetria en vivo: http://10.42.0.1:{a.puerto}  | registro: {ruta}", flush=True)
    time.sleep(a.minutos * 60)


if __name__ == "__main__":
    main()
