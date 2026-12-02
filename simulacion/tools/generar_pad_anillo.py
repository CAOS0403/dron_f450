#!/usr/bin/env python3
"""
Textura del pad REAL con anillo para la prueba offline (23 nov 2026).

Dibuja el ID 1 (18 cm), el ID 2 (2 cm) y el anillo de IDs 10-17 (30 mm) de DICT_4X4_50 en las
posiciones MEDIDAS del pad del F450 (real/pad_layout_20261119.json, marco del ID 1: x derecha,
y arriba del dibujo). Cada marcador se proyecta con las 4 esquinas del layout (orden de ArUco:
sup-izq, sup-der, inf-der, inf-izq), asi que conserva su giro real.

Salida: models/oscillating_platform/materials/textures/pad_anillo.png (lado --lado mm a --px-mm).
Solo la usa tools/prueba_offline.py --anillo; el mundo de Gazebo sigue con pad_anidado.png.
Uso: /usr/bin/python3 tools/generar_pad_anillo.py
"""
import argparse
import json
import os

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIC = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
SALIDA = os.path.join(RAIZ, "models/oscillating_platform/materials/textures/pad_anillo.png")
LAYOUT = os.path.join(RAIZ, "real", "pad_layout_20261119.json")


def marcador(idm, px):
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(DIC, idm, px)
    return cv2.aruco.drawMarker(DIC, idm, px)


def generar(layout=LAYOUT, lado_mm=320.0, px_mm=6.0, salida=SALIDA):
    esq = json.load(open(layout))["esquinas_m"]
    n = int(round(lado_mm * px_mm))
    img = np.full((n, n), 255, np.uint8)
    c = (n - 1) / 2.0
    k = 1000.0 * px_mm                                  # px por metro

    def a_px(xy):
        return [c + xy[0] * k, c - xy[1] * k]           # y arriba -> v hacia abajo

    # primero el ID 1 y el anillo, al final el ID 2 (va dentro de una celda blanca del ID 1)
    for idm in sorted((int(i) for i in esq), key=lambda i: (i == 2, i)):
        m = 200
        src = np.float32([[0, 0], [m, 0], [m, m], [0, m]])
        dst = np.float32([a_px(p) for p in esq[str(idm)]])
        M = cv2.getPerspectiveTransform(src, dst)
        im = cv2.warpPerspective(marcador(idm, m), M, (n, n), flags=cv2.INTER_NEAREST,
                                 borderValue=255)
        mask = cv2.warpPerspective(np.full((m, m), 255, np.uint8), M, (n, n),
                                   flags=cv2.INTER_NEAREST, borderValue=0)
        img = np.where(mask > 0, im, img)
    cv2.imwrite(salida, img)
    return salida, lado_mm / 1000.0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout", default=LAYOUT)
    ap.add_argument("--lado", type=float, default=320.0, help="lado de la textura [mm]")
    ap.add_argument("--px-mm", type=float, default=6.0)
    a = ap.parse_args()
    ruta, _ = generar(a.layout, a.lado, a.px_mm)
    print(f"Textura: {ruta}")


if __name__ == "__main__":
    main()
