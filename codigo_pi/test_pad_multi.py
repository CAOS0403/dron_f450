#!/usr/bin/env python3
"""Prueba de pad_multi.py con imagenes sinteticas (sin camara): dibuja el pad con el anillo a 20 cm,
lo proyecta con la calibracion real, calibra el layout y compara el centro estimado contra el real.
Uso: python3 test_pad_multi.py calib.npz
"""
import math
import sys

import cv2
import numpy as np

from pad_aruco import PadDetector
from pad_multi import PadPose, SIZES, calibrate

rng = np.random.default_rng(3)
calib = np.load(sys.argv[1])
K = calib["K"]; dist0 = np.zeros(5)
W, H = 1280, 800
PXMM = 5.0
LADO = 620.0                                   # mm de hoja
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

# posiciones reales (mm) y giro de cada marcador: cuadricula de 200 mm con errores de pegado
real = {1: (0.0, 0.0, 0.0)}
k = 10
for gy in (1, 0, -1):
    for gx in (-1, 0, 1):
        if gx == 0 and gy == 0:
            continue
        real[k] = (200.0 * gx + rng.normal(0, 3), 200.0 * gy + rng.normal(0, 3), rng.normal(0, 4)); k += 1
canvas = np.full((int(LADO * PXMM), int(LADO * PXMM)), 255, np.uint8)


def pega(i, x, y, ang):
    s = int(SIZES[i] * 1000 * PXMM)
    m = dic.generateImageMarker(i, s)
    M = cv2.getRotationMatrix2D((s / 2, s / 2), ang, 1.0)
    cx, cy = LADO * PXMM / 2 + x * PXMM, LADO * PXMM / 2 - y * PXMM
    M[:, 2] += (cx - s / 2, cy - s / 2)
    lay = cv2.warpAffine(m, M, canvas.shape[::-1], borderValue=255)
    mask = cv2.warpAffine(np.zeros_like(m), M, canvas.shape[::-1], borderValue=255)
    canvas[mask == 0] = lay[mask == 0]


for i, (x, y, ang) in real.items():
    pega(i, x, y, ang)


def render(cam_xy_mm, h_m, yaw_deg, tilt_deg=(0, 0), blur=0):
    """Camara mirando hacia abajo sobre (x, y) del pad a altura h. Devuelve (imagen, t_centro real, R)."""
    yaw = math.radians(yaw_deg)
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    base = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)          # pad -> camara mirando abajo
    rx, ry = (math.radians(a) for a in tilt_deg)
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    R = Ry @ Rx @ Rz @ base
    C = np.array([cam_xy_mm[0] / 1000, cam_xy_mm[1] / 1000, h_m])
    t = -R @ C
    Hpad = K @ np.column_stack([R[:, 0], R[:, 1], t])                    # (X, Y, 1) en m -> pixel
    A = np.array([[1 / PXMM / 1000, 0, -LADO / 2000], [0, -1 / PXMM / 1000, LADO / 2000], [0, 0, 1]])
    img = cv2.warpPerspective(canvas, Hpad @ A, (W, H), borderValue=200, flags=cv2.INTER_AREA)
    if blur:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    img = np.clip(img.astype(float) * 0.8 + 20 + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    return img, t, R


det = PadDetector()
# 1) calibracion: dron sostenido a 0.8-1.1 m viendo todo
frames = []
for _ in range(60):
    img, t, R = render(rng.normal(0, 40, 2), rng.uniform(0.85, 1.15), rng.uniform(-20, 20), rng.normal(0, 2, 2))
    frames.append(det.detect(img))
layout, res = calibrate(frames, K, dist0)
print("Calibracion (mm): id  n  centro medido  | real  | error")
for i in sorted(res):
    r = res[i]
    if r["ok"]:
        e = np.hypot(r["centro_mm"][0] - real[i][0], r["centro_mm"][1] - real[i][1])
        print(f"  {i:2d} {r['n']:3d} ({r['centro_mm'][0]:+7.1f},{r['centro_mm'][1]:+7.1f}) | ({real[i][0]:+7.1f},{real[i][1]:+7.1f}) | {e:.1f} mm  lado {r['lado_mm']}")
    else:
        print(f"  {i:2d} solo {r['n']} cuadros")
# 2) estimacion del centro a varias alturas y desviaciones
pp = PadPose(K, dist0, layout)
print("\nCentro del pad: altura, desviacion de la camara -> marcadores usados, error horizontal")
for h in (1.2, 0.8, 0.6, 0.4, 0.3, 0.2, 0.15):
    for off in ((0, 0), (0, 120), (0, 200), (150, 0), (200, 200), (0, 80)):
        errs, usados, nseen = [], set(), 0
        for _ in range(12):
            o = np.array(off, float) + rng.normal(0, 5, 2)
            tilt = rng.normal(0, 3, 2)
            img, t, R = render(o, h, rng.uniform(-10, 10), tilt, blur=0.6)
            c, ids = det.detect(img)
            # la actitud del dron no se simula con detalle: se pasa nivelado (peor caso para elegir la solucion)
            est = pp.estimate(c, ids, 0.0, 0.0, 180.0)
            if est is None:
                continue
            nseen += 1
            errs.append(np.linalg.norm(est[0] - t)); usados.update(est[2])
        print(f"  h {h:4.2f} m  camara en ({off[0]:+4d},{off[1]:+4d}) mm: visto {nseen:2d}/12"
              + (f"  ids {sorted(usados)}  error medio {np.mean(errs) * 1000:5.1f} mm  max {np.max(errs) * 1000:5.1f} mm" if errs else "  (ningun marcador en la imagen)"))
