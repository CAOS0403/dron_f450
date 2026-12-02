#!/usr/bin/env python3
"""Mide la camara con la MISMA configuracion que camstream.Camera (1280x800 YUV420, FrameRate 60):
fps real (SensorTimestamp), exposicion/ganancia que elige el AE, tiempo de ArUco + solvePnP y
latencia SensorTimestamp -> resultado. No toca la Pixhawk.
    python3 cam_bench.py [n_cuadros]"""
import os
import sys
import time

import cv2
import numpy as np
from picamera2 import Picamera2

N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
W, H, FPS = 1280, 800, 60
SIZES = {1: 0.18, 2: 0.05}
calib = np.load(os.path.expanduser("~/aruco/calib.npz"))
K, dist = calib["K"], calib["dist"]
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                              cv2.aruco.DetectorParameters())

cam = Picamera2(0)
# sensor_modes reconfigura la camara: leerlo ANTES de configure()
print("sensor_modes:", [(m["size"], m["format"], round(m["fps"], 1)) for m in cam.sensor_modes])
cfg = cam.create_video_configuration(main={"size": (W, H), "format": "YUV420"}, controls={"FrameRate": FPS})
cam.configure(cfg)
cc = cam.camera_configuration()
print("config main:", cc["main"], "raw:", cc.get("raw"))
print("controls:", cc["controls"])
cam.start()
for _ in range(60):  # dejar que converja el AE
    cam.capture_request().release()

ts, exp, gain, fdur, ae, lux = [], [], [], [], [], []
t_det, t_pnp, lat_mono, lat_boot, ids_seen = [], [], [], [], {}
for _ in range(N):
    req = cam.capture_request()
    t_got_m = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    t_got_b = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    md = req.get_metadata()
    gray = req.make_array("main")[:H, :W]
    assert gray.shape == (H, W), gray.shape
    req.release()
    t0 = time.perf_counter()
    corners, ids, _ = det.detectMarkers(gray)
    t1 = time.perf_counter()
    if ids is not None:
        for c, i in zip(corners, ids.flatten()):
            if int(i) in SIZES:
                h = SIZES[int(i)] / 2
                obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
                cv2.solvePnP(obj, c.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                ids_seen[int(i)] = ids_seen.get(int(i), 0) + 1
    t2 = time.perf_counter()
    t_res_m = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    t_res_b = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    st = md["SensorTimestamp"]
    ts.append(st)
    exp.append(md.get("ExposureTime"))
    gain.append(md.get("AnalogueGain"))
    fdur.append(md.get("FrameDuration"))
    ae.append(md.get("AeLocked"))
    t_det.append((t1 - t0) * 1e3)
    t_pnp.append((t2 - t1) * 1e3)
    lat_mono.append(((t_res_m - st) / 1e6, (t_got_m - st) / 1e6))
    lat_boot.append(((t_res_b - st) / 1e6, (t_got_b - st) / 1e6))
cam.stop()
last_md = md


def s(name, x, unit):
    x = np.asarray([v for v in x if v is not None], float)
    if x.size:
        print(f"{name:34s} media {x.mean():9.3f}  sd {x.std():8.3f}  min {x.min():9.3f}  "
              f"p95 {np.percentile(x, 95):9.3f}  max {x.max():9.3f} {unit}  (n={x.size})")


dts = np.diff(np.asarray(ts, float)) / 1e6
print(f"\ncuadros: {N}   fps sensor (1/media dt): {1000 / dts.mean():.2f}   cuadros saltados (dt>1.5x): "
      f"{int((dts > 1.5 * np.median(dts)).sum())}")
s("dt SensorTimestamp", dts, "ms")
s("ExposureTime", exp, "us")
s("AnalogueGain", gain, "x")
s("FrameDuration", fdur, "us")
s("detectMarkers", t_det, "ms")
s("solvePnP (todos los IDs)", t_pnp, "ms")
s("lat. sensor->array (MONOTONIC)", [l[1] for l in lat_mono], "ms")
s("lat. sensor->resultado (MONOTONIC)", [l[0] for l in lat_mono], "ms")
s("lat. sensor->resultado (BOOTTIME)", [l[0] for l in lat_boot], "ms")
print("IDs detectados (cuadros):", ids_seen)
print("metadata ultimo cuadro:", {k: last_md[k] for k in sorted(last_md) if k not in ("SensorBlackLevels",)})
