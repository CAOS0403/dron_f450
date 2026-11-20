#!/usr/bin/env python3
"""Compara PadDetector.detect (rapido) contra detect_v1 en un cuadro real y en sinteticos a varias alturas."""
import sys, time
import numpy as np, cv2
from pad_aruco import PadDetector
det = PadDetector()
def cmp(nombre, g):
    c1, i1 = det.detect_v1(g); c2, i2 = det.detect(g)
    a = {int(i): c.reshape(4, 2) for c, i in zip(c1, i1.flatten())} if i1 is not None else {}
    b = {int(i): c.reshape(4, 2) for c, i in zip(c2, i2.flatten())} if i2 is not None else {}
    dif = {k: float(np.abs(a[k] - b[k]).max()) for k in a if k in b}
    t = time.perf_counter(); [det.detect_v1(g) for _ in range(10)]; t1 = (time.perf_counter() - t) * 100
    t = time.perf_counter(); [det.detect(g) for _ in range(10)]; t2 = (time.perf_counter() - t) * 100
    print(f"{nombre:34s} v1 {sorted(a)} ({t1:.1f} ms) | rapido {sorted(b)} ({t2:.1f} ms) | falta {sorted(set(a) - set(b))} extra {sorted(set(b) - set(a))} | dif max px {max(dif.values()) if dif else 0:.2f} (ID1 {dif.get(1, float('nan')):.2f})")
    return set(a) - set(b)
for f in sys.argv[1:]:
    cmp(f.split("/")[-1], np.load(f))

# ---- sinteticos: pad con ID 1, ID 2 anidado en (-15,+15) mm y anillo a 21 cm ----
import math, json
rng = np.random.default_rng(1)
K = np.array([[1125.7, 0, 620.7], [0, 1127.6, 441.7], [0, 0, 1]])
W, H, PXMM, LADO = 1280, 800, 5.0, 660.0
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
canvas = np.full((int(LADO * PXMM),) * 2, 255, np.uint8)
def pega(i, lado_mm, x, y):
    s = int(lado_mm * PXMM); m = dic.generateImageMarker(i, s)
    cx, cy = int(LADO * PXMM / 2 + x * PXMM - s / 2), int(LADO * PXMM / 2 - y * PXMM - s / 2)
    canvas[cy:cy + s, cx:cx + s] = m
pega(1, 180, 0, 0); pega(2, 20, -15, 15)
for i, (x, y) in zip(range(10, 18), [(212, -3), (208, -211), (-203, 214), (-5, -212), (1, 208), (-219, -212), (-207, 1), (210, 202)]):
    pega(i, 30, x, y)
def render(cam, h, yaw, tilt, blur):
    yaw = math.radians(yaw); Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    rx, ry = (math.radians(a) for a in tilt)
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]]); Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    R = Ry @ Rx @ Rz @ np.diag([1.0, -1.0, -1.0]); t = -R @ np.array([cam[0] / 1000, cam[1] / 1000, h])
    A = np.array([[1 / PXMM / 1000, 0, -LADO / 2000], [0, -1 / PXMM / 1000, LADO / 2000], [0, 0, 1]])
    img = cv2.warpPerspective(canvas, K @ np.column_stack([R[:, 0], R[:, 1], t]) @ A, (W, H), borderValue=190, flags=cv2.INTER_AREA)
    img = cv2.GaussianBlur(img, (0, 0), blur)
    return np.clip(img.astype(float) * rng.uniform(0.5, 0.9) + rng.uniform(10, 40) + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
print("\naltura: de 20 cuadros -> veces que cada version vio ID 1 / ID 2 / algun marcador; anillo medio; ms")
for h in (1.6, 1.2, 0.9, 0.7, 0.5, 0.4, 0.3, 0.2, 0.12, 0.06):
    st = {"v1": [0, 0, 0, 0, 0.0], "rap": [0, 0, 0, 0, 0.0]}; dmax = 0.0
    for _ in range(20):
        g = render(rng.normal(0, 30 if h > 0.3 else 8, 2), h, rng.uniform(-30, 30), rng.normal(0, 3, 2), rng.uniform(0.5, 1.2))
        out = {}
        for n, f in (("v1", det.detect_v1), ("rap", det.detect)):
            t = time.perf_counter(); c, i = f(g); dt = (time.perf_counter() - t) * 1000
            d = {int(k): q.reshape(4, 2) for q, k in zip(c, i.flatten())} if i is not None else {}
            out[n] = d; s = st[n]; s[0] += 1 in d; s[1] += 2 in d; s[2] += bool(d); s[3] += sum(k >= 10 for k in d); s[4] += dt
        for k in out["v1"]:
            if k in out["rap"]: dmax = max(dmax, float(np.abs(out["v1"][k] - out["rap"][k]).max()))
    f = lambda s: f"ID1 {s[0]:2d} ID2 {s[1]:2d} alguno {s[2]:2d} anillo {s[3] / 20:.1f} {s[4] / 20:5.1f} ms"
    print(f"  h {h:4.2f} m | v1: {f(st['v1'])} | rapido: {f(st['rap'])} | dif max esquinas {dmax:.2f} px")
