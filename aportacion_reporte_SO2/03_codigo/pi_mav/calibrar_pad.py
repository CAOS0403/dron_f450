#!/usr/bin/env python3
"""Calibra el pad con anillo: mide donde quedo cada ArUco (IDs 2 y 10-17) respecto al centro del ID 1.

Uso (en la Pi, dron desarmado):  python3 ~/mav/calibrar_pad.py [--seg 25]
Sostener el dron a 0.8-1.1 m sobre el pad, mas o menos nivelado, viendo el ID 1 y el anillo completo;
moverlo despacio unos centimetros hacia cada lado. Para el ID 2 (20 mm) bajar un momento a ~0.5 m.
Guarda ~/mav/pad_layout.json (el anterior queda como .bak). Video en :8000 mientras corre.
"""
import argparse
import os
import shutil
import subprocess
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/aruco"))
sys.path.insert(0, os.path.expanduser("~/mav"))
from camstream import Camera, VideoServer, put_lines  # noqa: E402
from pad_aruco import PadDetector  # noqa: E402
from pad_multi import LAYOUT_PATH, SIZES, calibrate, save_layout, side_px  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--seg", type=float, default=25.0, help="segundos de captura")
p.add_argument("--calib", default=os.path.expanduser("~/aruco/calib.npz"))
p.add_argument("--camera", type=int, default=0)
args = p.parse_args()
c = np.load(args.calib)
K, dist = c["K"], c["dist"]
STREAM_SVC = "stream_vuelo"
was_on = subprocess.run(["systemctl", "--user", "is-active", "--quiet", STREAM_SVC]).returncode == 0
if was_on:
    subprocess.run(["systemctl", "--user", "stop", STREAM_SVC]); time.sleep(1)
cam = Camera(args.camera)
video = VideoServer(max_fps=12)
det = PadDetector()
frames, cuenta, t0, last = [], {}, time.monotonic(), 0.0
try:
    while time.monotonic() - t0 < args.seg:
        gray = cam.gray()
        corners, ids = det.detect(gray)
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        vistos = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(view, corners, ids)
            d = {int(i): q for q, i in zip(corners, ids.flatten())}
            vistos = sorted(d)
            if 1 in d and side_px(d[1]) >= 80:
                frames.append((corners, ids))
                for i in d:
                    if i != 1 and i in SIZES:
                        cuenta[i] = cuenta.get(i, 0) + 1
        falta = [i for i in sorted(SIZES) if i != 1 and cuenta.get(i, 0) < 15]
        lines = [f"CALIBRANDO PAD  {args.seg - (time.monotonic() - t0):.0f} s  cuadros utiles {len(frames)}",
                 f"se ven: {vistos}", f"faltan: {falta if falta else 'ninguno'}"]
        put_lines(view, lines, color=(0, 255, 0) if not falta else (0, 200, 255))
        video.publish(cv2.resize(view, (640, 400), interpolation=cv2.INTER_AREA))
        if time.monotonic() - last > 1.0:
            last = time.monotonic(); print(" | ".join(lines), flush=True)
finally:
    cam.cam.close()
    if was_on:
        subprocess.run(["systemctl", "--user", "start", STREAM_SVC])
layout, res = calibrate(frames, K, dist)
print(f"\nCuadros utiles (con el ID 1): {len(frames)}")
print(" id  cuadros  centro x,y (mm)      dist. al centro  lado medido (esperado)  ruido")
for i in sorted(SIZES):
    if i == 1:
        continue
    r = res.get(i)
    if r is None:
        print(f" {i:2d}  NO SE VIO")
    elif not r["ok"]:
        print(f" {i:2d}  solo {r['n']} cuadros: NO se guarda")
    else:
        print(f" {i:2d}  {r['n']:5d}   ({r['centro_mm'][0]:+7.1f}, {r['centro_mm'][1]:+7.1f})   {r['dist_centro_mm']:7.1f} mm"
              f"      {r['lado_mm']:5.1f} ({r['lado_esperado_mm']:.0f}) mm        {r['ruido_mm']:.2f} mm")
if len(layout) < 3:
    print("\nMuy pocos marcadores: NO se guardo nada."); sys.exit(1)
if os.path.exists(LAYOUT_PATH):
    shutil.copy(LAYOUT_PATH, LAYOUT_PATH + ".bak")
save_layout(layout, extra={"cuadros": len(frames), "resumen": {str(k): v for k, v in res.items()}})
print(f"\nGuardado {LAYOUT_PATH} con los IDs {sorted(layout)}")
