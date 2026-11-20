#!/usr/bin/env python3
"""Posicion y angulo de los marcadores ArUco para aterrizar.

Usa el marcador grande desde lejos y cambia al chico cuando lo ve (de cerca
el chico es mas preciso y el grande deja de caber en la imagen).

    python3 landing.py --marker 1:0.18 --marker 2:0.05

--marker ID:LADO_EN_METROS  (mide el cuadro negro exterior con regla, sin el margen blanco)

Ejes en el marco de la camara (metros):
    x  -> derecha de la imagen
    y  -> abajo de la imagen
    z  -> hacia adelante (distancia frente a la camara)
yaw = giro del marcador alrededor del eje de la camara (grados).
"""
import argparse
import math
import time

import cv2
import numpy as np

from camstream import Camera, VideoServer, put_lines

parser = argparse.ArgumentParser()
parser.add_argument("--camera", type=int, default=0)
parser.add_argument("--dict", default="DICT_4X4_50")
parser.add_argument("--calib", default="calib.npz")
parser.add_argument("--marker", action="append", default=[],
                    help="ID:lado_m, ej. 1:0.18 (se puede repetir)")
args = parser.parse_args()

sizes = {int(i): float(s) for i, s in (m.split(":") for m in (args.marker or ["1:0.18", "2:0.05"]))}

try:
    calib = np.load(args.calib)
except FileNotFoundError:
    raise SystemExit(f"No existe {args.calib}. Primero corre calibrate.py.")
K, dist = calib["K"], calib["dist"]

detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
    cv2.aruco.DetectorParameters())


def marker_pose(corners, side):
    """solvePnP con las 4 esquinas en el orden de ArUco: sup-izq, sup-der, inf-der, inf-izq."""
    h = side / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (rvec, tvec.flatten()) if ok else (None, None)


def yaw_deg(rvec):
    R, _ = cv2.Rodrigues(rvec)
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


cam = Camera(args.camera)
video = VideoServer()
last_print, frames, t0 = 0.0, 0, time.time()

while True:
    gray = cam.gray()
    corners, ids, _ = detector.detectMarkers(gray)
    view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    poses = {}
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(view, corners, ids)
        for c, i in zip(corners, ids.flatten()):
            if i in sizes:
                rvec, tvec = marker_pose(c, sizes[i])
                if rvec is not None:
                    poses[i] = (rvec, tvec)
                    cv2.drawFrameAxes(view, K, dist, rvec, tvec, sizes[i] * 0.5)

    # Objetivo: el marcador mas chico que se vea (el mas preciso de cerca).
    target = min(poses, key=lambda i: sizes[i]) if poses else None

    frames += 1
    fps = frames / (time.time() - t0)
    lines = [f"{fps:.0f} fps"]
    if target is not None:
        rvec, (x, y, z) = poses[target]
        lines.append(f"Objetivo ID {target}  ({sizes[target] * 100:.0f} cm)")
        lines.append(f"x={x:+.3f}  y={y:+.3f}  z={z:.3f} m")
        lines.append(f"dist={math.hypot(x, y, z):.3f} m  yaw={yaw_deg(rvec):+.0f} deg")
        if time.time() - last_print > 0.2:
            print(f"[ID {target}] x={x:+.3f} y={y:+.3f} z={z:.3f} m  yaw={yaw_deg(rvec):+.0f} deg", flush=True)
            last_print = time.time()
    else:
        lines.append("Sin marcador")
    put_lines(view, lines)
    video.publish(view)
