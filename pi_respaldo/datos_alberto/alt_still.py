#!/usr/bin/env python3
"""Solo lectura: escucha N s (default 60) y reporta que mensajes de altura llegan, a que
frecuencia, y media/sd de altura y velocidad vertical (todo con + = arriba).
No pide tasas ni cambia nada: mide lo que la Pixhawk ya manda por el servicio mavproxy."""
import sys
import time

import numpy as np
from pymavlink import mavutil

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551", source_system=255, source_component=190)
if m.wait_heartbeat(timeout=10) is None:
    raise SystemExit("sin heartbeat")
data = {"LOCAL_POSITION_NED": [], "GLOBAL_POSITION_INT": [], "VFR_HUD": [], "ATTITUDE": [], "EKF_STATUS_REPORT": []}
flags = None
t0 = time.time()
while time.time() - t0 < DUR:
    msg = m.recv_match(type=list(data), blocking=True, timeout=1)
    if msg is None or msg.get_srcSystem() != m.target_system:
        continue
    t, ty = time.time(), msg.get_type()
    if ty == "LOCAL_POSITION_NED":
        data[ty].append((t, -msg.z, -msg.vz))
    elif ty == "GLOBAL_POSITION_INT":
        data[ty].append((t, msg.relative_alt / 1000, -msg.vz / 100, msg.alt / 1000))
    elif ty == "VFR_HUD":
        data[ty].append((t, msg.alt, msg.climb))
    elif ty == "ATTITUDE":
        data[ty].append((t,))
    else:
        flags = msg.flags
        data[ty].append((t,))

print(f"duracion {DUR:.0f} s")
names = {"LOCAL_POSITION_NED": ("alt=-z [m]", "vz_arriba=-vz [m/s]"),
         "GLOBAL_POSITION_INT": ("relative_alt [m]", "vz_arriba [m/s]", "alt AMSL [m]"),
         "VFR_HUD": ("alt [m]", "climb [m/s]")}
for ty, rows in data.items():
    if not rows:
        print(f"{ty:20s} NO LLEGA")
        continue
    a = np.asarray(rows, float)
    hz = (len(a) - 1) / (a[-1, 0] - a[0, 0]) if len(a) > 1 else float("nan")
    print(f"{ty:20s} {len(a)} msgs  {hz:.2f} Hz")
    for k, n in enumerate(names.get(ty, ()), start=1):
        col = a[:, k]
        print(f"    {n:22s} media {col.mean():+.4f}  sd {col.std():.4f}  min {col.min():+.4f}  max {col.max():+.4f}")
if flags is not None:
    print(f"EKF_STATUS_REPORT.flags = 0x{flags:x}")
