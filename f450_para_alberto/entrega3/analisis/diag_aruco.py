"""Captura un cuadro crudo y diagnostica ArUco (no habla con la Pixhawk)."""
import os, sys, subprocess, time
import cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/aruco"))
# liberar la camara
subprocess.run("pkill -f '[h]over_1m.py'; systemctl --user stop stream_vuelo", shell=True)
time.sleep(2)
from camstream import Camera
cam = Camera(0)
for _ in range(10):
    g = cam.gray()
cv2.imwrite("/tmp/diag_raw.png", g)
cam.cam.close()
subprocess.run("systemctl --user start stream_vuelo", shell=True)
print("brillo medio", g.mean(), "min/max", g.min(), g.max())
cal = np.load(os.path.expanduser("~/aruco/calib.npz")); K, dist = cal["K"], cal["dist"]
for name in ["DICT_4X4_50", "DICT_4X4_100", "DICT_5X5_50", "DICT_6X6_50", "DICT_ARUCO_ORIGINAL"]:
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
    prm = cv2.aruco.DetectorParameters()
    c, ids, rej = cv2.aruco.ArucoDetector(d, prm).detectMarkers(g)
    out = []
    if ids is not None:
        for cc, i in zip(c, ids.flatten()):
            p = cc.reshape(4, 2); side = np.mean([np.linalg.norm(p[k] - p[(k + 1) % 4]) for k in range(4)])
            out.append((int(i), round(float(side), 1), tuple(int(v) for v in p.mean(0))))
    print(name, "detectados (id, lado_px, centro):", out, " rechazados:", len(rej))
# candidatos rechazados grandes con 4x4
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
c, ids, rej = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(g)
big = sorted(rej, key=lambda r: -cv2.contourArea(r.reshape(4, 2)))[:3]
for r in big:
    print("rechazado grande: area", int(cv2.contourArea(r.reshape(4, 2))), "esquinas", r.reshape(4, 2).astype(int).tolist())
v = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
if ids is not None: cv2.aruco.drawDetectedMarkers(v, c, ids)
cv2.aruco.drawDetectedMarkers(v, big, borderColor=(0, 0, 255))
cv2.imwrite("/tmp/diag_anot.jpg", v)
