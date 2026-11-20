#!/usr/bin/env python3
"""Video ligero para ver la camara en vuelo por la Wi-Fi dron-pi: http://10.42.0.1:8000

640x400 a ~12 fps (~1.5 Mbit/s) con los ArUco marcados y su distancia. Solo lee la camara:
no habla con la Pixhawk. La camara la usa un solo proceso: paralo antes de hover_1m.py.
"""
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/aruco"))
from camstream import Camera, VideoServer, put_lines  # noqa: E402
from pad_aruco import PadDetector, SIZES  # noqa: E402

cal = np.load(os.path.expanduser("~/aruco/calib.npz"))
K, dist = cal["K"], cal["dist"]
det = PadDetector()
cam = Camera(0)
video = VideoServer(max_fps=12)
print("Video ligero en http://10.42.0.1:8000 (Wi-Fi dron-pi) o http://192.168.137.242:8000", flush=True)
t_last, n, fps = time.monotonic(), 0, 0.0
while True:
    g = cam.gray()
    corners, ids = det.detect(g)
    v = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    lines = []
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(v, corners, ids)
        for c, i in zip(corners, ids.flatten()):
            if int(i) in SIZES:
                h = SIZES[int(i)] / 2
                obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
                ok, _, t = cv2.solvePnP(obj, c.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    t = t.flatten()
                    lines.append(f"ID {int(i)}: dist {t[2]:.2f} m  x {t[0]:+.2f}  y {t[1]:+.2f}")
    n += 1
    now = time.monotonic()
    if now - t_last >= 1:
        fps, n, t_last = n / (now - t_last), 0, now
    v = cv2.resize(v, (640, 400), interpolation=cv2.INTER_AREA)
    put_lines(v, [f"{fps:.0f} fps camara"] + (lines or ["sin marcador"]))
    video.publish(v)
