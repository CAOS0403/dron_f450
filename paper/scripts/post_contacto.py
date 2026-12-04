"""Seccion 10 ("Staying on the platform"): inclinacion, salida de motores y desarme despues del contacto.

Cada aterrizaje se liga a su sesion del grabador comparando el roll de los dos logs en su reloj comun (t = t_mono).
Ventana: del contacto declarado (ultima fila del CSV del intento) al desarme (bit 128 de base_mode en HEARTBEAT),
o 8 s si no hay desarme.
"""
import bisect
import glob
import math
import statistics as st

import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
from comun_vuelos import aterrizajes, leer_csv, num, serie

for s in "123":
    sesiones = {}
    filas = []
    for carpeta, row, p in aterrizajes(s):
        for sd in glob.glob(str(carpeta / "grabador" / "sesion_*")):
            if sd not in sesiones:
                try:
                    t, v = serie(sd + "/ATTITUDE.csv", ["roll", "pitch"])
                    sesiones[sd] = (t, [(float(a), float(b)) for a, b in v])
                except FileNotFoundError:
                    sesiones[sd] = ([], [])
        r = leer_csv(p)
        t = [num(x["t"]) for x in r]
        ro = [num(x["roll"]) for x in r]
        mejor = None
        for sd, (ta, va) in sesiones.items():
            if not ta or not sd.startswith(str(carpeta)) or ta[0] > t[0] or ta[-1] < t[-1]:
                continue
            err = []
            for ti, rr in zip(t[::5], ro[::5]):
                i = bisect.bisect_left(ta, ti)
                if rr is not None and 0 < i < len(ta):
                    err.append(abs(va[i][0] - rr))
            if err and (mejor is None or st.median(err) < mejor[0]):
                mejor = (st.median(err), sd)
        if mejor is None or mejor[0] > 0.02:
            continue
        sd = mejor[1]
        ta, va = sesiones[sd]
        tc = t[-1]
        th, vh = serie(sd + "/HEARTBEAT.csv", ["base_mode", "type"])
        t_des = next((tt for tt, (bm, ty) in zip(th, vh) if tt > tc and ty == "2" and bm and not int(bm) & 128), None)
        te = t_des if t_des else tc + 8
        incl = [math.degrees(math.acos(max(-1, min(1, math.cos(a) * math.cos(b)))))
                for tt, (a, b) in zip(ta, va) if tc <= tt <= te]
        ts, vs = serie(sd + "/SERVO_OUTPUT_RAW.csv", ["servo1_raw", "servo2_raw", "servo3_raw", "servo4_raw"])
        pwm = [st.mean(float(z) for z in q) for tt, q in zip(ts, vs) if tc <= tt <= te]
        filas.append((row["log"], max(incl) if incl else None, st.median(pwm) if pwm else None, te - tc))
    volc = [f for f in filas if f[1] and f[1] > 25]
    print(f"Set {s}: {len(filas)} aterrizajes ligados; inclinacion > 25 grados en {len(volc)}: "
          + ", ".join(f"{f[0]} ({f[1]:.0f} grados)" for f in volc))
    if filas:
        print(f"   contacto a desarme {min(f[3] for f in filas):.1f}-{max(f[3] for f in filas):.1f} s; "
              f"PWM mediana por aterrizaje {min(f[2] for f in filas if f[2]):.0f}-{max(f[2] for f in filas if f[2]):.0f} us")
