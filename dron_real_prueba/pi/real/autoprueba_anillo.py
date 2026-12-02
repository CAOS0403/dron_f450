#!/usr/bin/env python3
"""
Autoprueba del detector con anillo (real/detector_anillo.py) con imagenes sinteticas.

Dibuja el pad actual (ID 1, ID 2 y anillo 10-17 en las posiciones de pad_layout_20261119.json)
visto por la OV9281 con su calibracion real (distorsion incluida), a varias alturas,
desplazamientos e inclinaciones, y compara el centro del pad que da cada detector con la verdad:
  - DetectorPad (el de la simulacion, IDs 1 y 2),
  - DetectorAnillo (IDs 1, 2 y anillo).
Sale con codigo 1 si el detector con anillo falla donde el original detecta, o si su error es grande.

  python3 real/autoprueba_anillo.py [--guardar carpeta]   (corre en la PC o en el Pi, sin camara)
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "scripts"))
from detector_anillo import DetectorAnillo, cargar_layout, LAYOUT_DEFECTO  # noqa: E402
from entradas_pi import cargar_calibracion, cargar_config  # noqa: E402
from vision_pad import DetectorPad  # noqa: E402

RES = 0.25e-3            # m por pixel de la textura del pad
MEDIO = 0.17             # la textura cubre +-17 cm


def marcador(i, px):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, i, px)
    return cv2.aruco.drawMarker(d, i, px)


def a_textura(p):
    p = np.asarray(p, float)
    return np.stack([(p[..., 0] + MEDIO) / RES, (MEDIO - p[..., 1]) / RES], -1).astype(np.float32)


def textura_pad(layout):
    n = int(round(2 * MEDIO / RES))
    tex = np.full((n, n), 255, np.uint8)
    for i in sorted(layout, key=lambda k: (k == 2, k)):      # el ID 2 al final, encima del ID 1
        c = layout[i][:, :2]
        if i == 2:       # margen blanco de una celda alrededor del ID 2, como en el pad impreso
            centro = c.mean(0)
            m = centro + (c - centro) * (8.0 / 6.0)
            cv2.fillConvexPoly(tex, np.round(a_textura(m)).astype(np.int32), 255)
        lado_px = 600
        img = marcador(i, lado_px)
        src = np.float32([[0, 0], [lado_px, 0], [lado_px, lado_px], [0, lado_px]])
        H = cv2.getPerspectiveTransform(src, a_textura(c))
        warp = cv2.warpPerspective(img, H, (n, n), flags=cv2.INTER_AREA, borderValue=255)
        mask = cv2.warpPerspective(np.full_like(img, 255), H, (n, n), flags=cv2.INTER_NEAREST)
        tex[mask > 0] = warp[mask > 0]
    return tex


class Render:
    def __init__(self, K, dist, wh):
        self.K, self.dist, (self.w, self.h) = K, dist, wh
        u, v = np.meshgrid(np.arange(self.w, dtype=np.float32), np.arange(self.h, dtype=np.float32))
        pts = np.stack([u.ravel(), v.ravel()], -1).reshape(-1, 1, 2)
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-7)
        if hasattr(cv2, "undistortPointsIter"):          # OpenCV 4.x (Pi: 4.10) no acepta criteria= en undistortPoints
            n = cv2.undistortPointsIter(pts, K, dist, None, None, crit)
        else:                                            # OpenCV 5.x
            n = cv2.undistortPoints(pts, K, dist, criteria=crit)
        self.rayos = np.concatenate([n.reshape(-1, 2), np.ones((n.shape[0], 1), np.float32)], 1)

    def imagen(self, tex, R, t):
        nrm = R[:, 2]
        den = self.rayos @ nrm
        s = (nrm @ t) / np.where(np.abs(den) < 1e-9, 1e-9, den)
        X = self.rayos * s[:, None]
        P = (X - t) @ R                          # = R^T (X - t)
        uv = a_textura(P[:, :2])
        mx = uv[:, 0].reshape(self.h, self.w)
        my = uv[:, 1].reshape(self.h, self.w)
        fuera = (s <= 0).reshape(self.h, self.w)
        img = cv2.remap(tex, mx, my, cv2.INTER_AREA if hasattr(cv2, "INTER_AREA") else cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=150)
        img[fuera] = 150
        return img


def rot(rx, ry):
    cx, sx, cy, sy = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    return Rx @ Ry @ np.diag([1.0, -1.0, -1.0])     # pad mirando a la camara


CASOS = [  # (altura del lente [m], dx, dy [m] del centro del pad en la camara, inclinacion [grados])
    (1.20, 0.00, 0.00, 0), (1.20, 0.30, -0.15, 5), (0.80, 0.00, 0.00, 0), (0.80, 0.20, 0.10, -6),
    (0.60, 0.05, 0.05, 3), (0.45, 0.00, 0.00, 0), (0.40, 0.15, 0.00, 0), (0.35, 0.00, 0.12, 4),
    (0.30, 0.00, 0.00, 0), (0.25, 0.10, 0.00, -3), (0.20, 0.00, 0.00, 0), (0.20, 0.00, 0.10, 0),
    (0.15, 0.00, 0.00, 0), (0.15, 0.08, 0.00, 2), (0.12, 0.00, 0.06, 0), (0.10, 0.00, 0.00, 0),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(AQUI, "config_f450.json"))
    ap.add_argument("--layout", default=LAYOUT_DEFECTO)
    ap.add_argument("--guardar", default=None, help="carpeta para guardar las imagenes")
    a = ap.parse_args()
    cfg = cargar_config(a.config)
    K, dist = cargar_calibracion(cfg["camara"], base=AQUI)
    wh = (int(cfg["camara"]["ancho"]), int(cfg["camara"]["alto"]))
    pad = cfg["pad"]
    kw = dict(K_=K, dist=dist, centro_chico=pad.get("centro_chico_m"), preferir=pad.get("preferir", "grande"))
    layout = cargar_layout(a.layout)
    base = DetectorPad(pad["lado_grande_m"], pad["lado_chico_m"], **kw)
    anillo = DetectorAnillo(pad["lado_grande_m"], pad["lado_chico_m"], layout=layout, **kw)
    tex = textura_pad(layout)
    rend = Render(K, dist, wh)
    if a.guardar:
        os.makedirs(a.guardar, exist_ok=True)
    print(f"Autoprueba del detector con anillo ({os.path.basename(a.layout)}), OpenCV {cv2.__version__}")
    print("  h[m]   dx    dy  incl | original: ID  error[mm] | anillo: IDs usados        error[mm]  ms")
    fallas, n_orig, n_anillo, errs = 0, 0, 0, []
    for h, dx, dy, inc in CASOS:
        R = rot(math.radians(inc), math.radians(inc * 0.5))
        t = np.array([dx, dy, h])
        img = rend.imagen(tex, R, t)
        if a.guardar:
            cv2.imwrite(os.path.join(a.guardar, f"h{h:.2f}_x{dx:+.2f}_y{dy:+.2f}.png"), img)
        d0 = base.detectar(img)
        t0 = time.perf_counter()
        d1 = anillo.detectar(img)
        ms = (time.perf_counter() - t0) * 1000
        e0 = np.linalg.norm(d0[0]["punto_cv"] - t) * 1000 if d0 else None
        e1 = np.linalg.norm(d1[0]["punto_cv"] - t) * 1000 if d1 else None
        n_orig += d0 != []
        n_anillo += d1 != []
        usados = d1[0].get("ids_usados", [d1[0]["id"]]) if d1 else []
        mal = (d0 and not d1) or (e1 is not None and e1 > max(8.0, 0.02 * h * 1000))
        fallas += bool(mal)
        if e1 is not None:
            errs.append(e1)
        print(f"  {h:4.2f} {dx:+5.2f} {dy:+5.2f} {inc:+4d} | "
              f"{(str(d0[0]['id']) if d0 else '-'):>11} {('%.1f' % e0) if e0 is not None else '-':>9} | "
              f"{str(usados):26s} {('%.1f' % e1) if e1 is not None else '-':>6} {ms:5.1f}"
              + ("   <-- FALLA" if mal else ""))
    print(f"Detecta: original {n_orig}/{len(CASOS)}, con anillo {n_anillo}/{len(CASOS)}; "
          f"error con anillo mediana {np.median(errs) if errs else float('nan'):.1f} mm, "
          f"max {max(errs) if errs else float('nan'):.1f} mm")
    print("AUTOPRUEBA ANILLO:", "OK" if fallas == 0 else f"{fallas} FALLA(S)")
    return 0 if fallas == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
