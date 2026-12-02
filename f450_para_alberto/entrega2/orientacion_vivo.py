#!/usr/bin/env python3
"""
Stream para corregir la orientacion de la camara a mano: http://10.42.0.1:8000 (Wi-Fi)
o http://192.168.137.242:8000 (cable).

Muestra la camara con el pad detectado y flechas de hacia donde el programa cree que
estan la NARIZ (roja) y la DERECHA (verde) del dron. Con los botones se prueba cada
valor de "arriba_imagen" (adelante, derecha, izquierda, atras) y se ve en vivo como
cambian las flechas y los valores adelante / derecha.

"Guardar" escribe el valor elegido en real/config_dron.json (antes deja una copia
config_dron.json.bak_<hora>). Nada mas cambia. No usa el Pixhawk.

Uso: python3 orientacion_vivo.py [--minutos 30] [--puerto 8000]
"""
import argparse
import json
import os
import shutil
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

PAQ = os.path.expanduser("~/dron_f450_sim")
sys.path.insert(0, os.path.join(PAQ, "real"))
sys.path.insert(0, os.path.join(PAQ, "scripts"))

import cv2                # noqa: E402
import numpy as np        # noqa: E402
from entradas_pi import EntradasPi, cargar_calibracion, cargar_config   # noqa: E402
from vision_pad import DetectorPad                                       # noqa: E402
import aterrizaje_pd_ff as apf                                           # noqa: E402

CONFIG = os.path.join(PAQ, "real", "config_dron.json")
OPCIONES = ("adelante", "derecha", "izquierda", "atras")
lock = threading.Lock()
st = {"jpg": None, "arriba": "adelante", "guardado": None, "texto": ""}


def leer_arriba():
    with open(CONFIG) as f:
        return json.load(f)["camara"].get("arriba_imagen", "adelante")


def guardar(valor):
    with open(CONFIG) as f:
        cfg = json.load(f)
    viejo = cfg["camara"].get("arriba_imagen")
    copia = CONFIG + ".bak_" + time.strftime("%Y%m%d_%H%M%S")
    shutil.copy2(CONFIG, copia)
    cfg["camara"]["arriba_imagen"] = valor
    tmp = CONFIG + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)
        f.write("\n")
    os.replace(tmp, CONFIG)
    return viejo, copia


def dibujar(gris, dets, arriba, t_cam):
    R_cam = apf.R_camara(arriba)
    h, w = gris.shape
    img = cv2.cvtColor(cv2.resize(gris, (w // 2, h // 2)), cv2.COLOR_GRAY2BGR)
    H, W = img.shape[:2]
    c = (W // 2, H // 2)
    cv2.drawMarker(img, c, (0, 255, 255), cv2.MARKER_CROSS, 30, 1)
    for eje, nombre, color in ((0, "NARIZ", (0, 0, 255)), (1, "DERECHA", (0, 200, 0))):
        v = R_cam.T @ np.eye(3)[eje]
        p = (int(c[0] + 90 * v[0]), int(c[1] + 90 * v[1]))
        cv2.arrowedLine(img, c, p, color, 3, tipLength=0.2)
        cv2.putText(img, nombre, (p[0] - 30, p[1] + (18 if v[1] > 0 else -8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    if dets:
        for k, d in enumerate(dets):
            pts = (d["esquinas"] * 0.5).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (0, 255, 0) if k == 0 else (255, 160, 0), 2)
        d = dets[0]
        frd = R_cam @ d["punto_cv"] + t_cam
        txt = (f"ID {d['id']}  adelante {frd[0] * 100:+.1f} cm   derecha {frd[1] * 100:+.1f} cm   "
               f"abajo {frd[2] * 100:.1f} cm")
        col = (0, 255, 0)
    else:
        txt, col = "SIN PAD", (0, 0, 255)
    cv2.rectangle(img, (0, 0), (W, 30), (0, 0, 0), -1)
    cv2.putText(img, f"arriba_imagen = {arriba}", (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    cv2.rectangle(img, (0, H - 30), (W, H), (0, 0, 0), -1)
    cv2.putText(img, txt, (8, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
    return jpg.tobytes() if ok else None, txt


PAGINA = """<!doctype html><html><head><meta charset="utf-8"><title>Orientacion F450</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:960px}button{font-size:18px;margin:4px;padding:8px 14px;border-radius:6px;border:0}
.o{background:#345;color:#fff}.o.act{background:#c60}.g{background:#174;color:#fff}#m{min-height:24px;padding:6px}
p{max-width:900px;margin:6px auto;text-align:left}</style></head><body>
<img src="/stream">
<div id="b"></div>
<div><button class="g" onclick="guardar()">Guardar en config_dron.json</button></div>
<div id="m"></div>
<p>1. Pon el pad debajo. 2. Prueba los botones hasta que la flecha ROJA apunte a la nariz real del dron
y la VERDE a su derecha. 3. Comprueba: al mover el pad hacia la nariz, <b>adelante</b> crece; hacia la derecha,
<b>derecha</b> crece. 4. Guardar. Si ningun boton deja las dos flechas bien, la imagen esta en espejo: no guardes y avisa.</p>
<script>
const OP=%OPCIONES%;
async function est(){const j=await (await fetch('/estado',{cache:'no-store'})).json();
 document.getElementById('b').innerHTML=OP.map(o=>`<button class="o ${o==j.arriba?'act':''}" onclick="pon('${o}')">${o}</button>`).join('');
 if(j.guardado)document.getElementById('m').textContent=j.guardado;}
async function pon(o){await fetch('/poner?v='+o);est();}
async function guardar(){const r=await (await fetch('/guardar',{method:'POST'})).json();document.getElementById('m').textContent=r.msg;}
est();setInterval(est,2000);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutos", type=float, default=30)
    ap.add_argument("--puerto", type=int, default=8000)
    a = ap.parse_args()

    cfg = cargar_config(CONFIG)
    K, dist = cargar_calibracion(cfg["camara"])
    pad = cfg["pad"]
    det = DetectorPad(pad["lado_grande_m"], pad["lado_chico_m"], K_=K, dist=dist,
                      centro_chico=pad.get("centro_chico_m"), preferir=pad.get("preferir", "grande"))
    t_cam = np.asarray(cfg["camara"].get("t_cam_m", [0, 0, 0]), float)
    st["arriba"] = leer_arriba()
    ent = EntradasPi(cfg["camara"])

    def camara():
        visto, t_img = 0, 0.0
        while True:
            n, _, gris = ent.ultima_imagen()
            if n == visto or gris is None or time.monotonic() - t_img < 0.08:
                time.sleep(0.005)
                continue
            visto, t_img = n, time.monotonic()
            try:
                dets = det.detectar(gris)
                with lock:
                    arriba = st["arriba"]
                j, txt = dibujar(gris, dets, arriba, t_cam)
                with lock:
                    st["jpg"], st["texto"] = j, txt
            except Exception as e:
                print("error:", e, flush=True)

    class M(BaseHTTPRequestHandler):
        def _json(self, d):
            b = json.dumps(d).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=c")
                self.end_headers()
                ult = None
                try:
                    while True:
                        with lock:
                            j = st["jpg"]
                        if j is not None and j is not ult:
                            ult = j
                            self.wfile.write(b"--c\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                        time.sleep(0.05)
                except OSError:
                    return
            elif u.path == "/estado":
                with lock:
                    self._json({"arriba": st["arriba"], "guardado": st["guardado"], "texto": st["texto"]})
            elif u.path == "/poner":
                v = parse_qs(u.query).get("v", [""])[0]
                if v in OPCIONES:
                    with lock:
                        st["arriba"] = v
                    print(f"[{time.strftime('%H:%M:%S')}] probando arriba_imagen = {v}", flush=True)
                self._json({"ok": v in OPCIONES})
            else:
                b = PAGINA.replace("%OPCIONES%", json.dumps(list(OPCIONES))).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(b)

        def do_POST(self):
            if urlparse(self.path).path != "/guardar":
                self.send_response(404)
                self.end_headers()
                return
            with lock:
                v = st["arriba"]
            try:
                viejo, copia = guardar(v)
                msg = f"Guardado: arriba_imagen {viejo} -> {v}. Copia del anterior: {os.path.basename(copia)}"
            except Exception as e:
                msg = f"No se pudo guardar: {e}"
            with lock:
                st["guardado"] = msg
            print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)
            self._json({"msg": msg})

        def log_message(self, *x):
            pass

    threading.Thread(target=camara, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", a.puerto), M)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Orientacion en vivo: http://10.42.0.1:{a.puerto} (Wi-Fi) y http://192.168.137.242:{a.puerto} "
          f"(cable). Se cierra sola en {a.minutos:.0f} min.", flush=True)
    try:
        time.sleep(a.minutos * 60)
    except KeyboardInterrupt:
        pass
    ent.cerrar()


if __name__ == "__main__":
    main()
