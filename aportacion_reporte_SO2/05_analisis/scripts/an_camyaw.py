"""Que cam_yaw es el correcto? Con la orientacion buena, la posicion del pad compensada por la
inclinacion no cambia cuando el dron se inclina (pendiente ~0). Con la camara volteada la
pendiente es ~2x la altura (m/rad). Uso: python3 an_camyaw.py hover_XXXX.csv"""
import csv, math, sys
import numpy as np
def R(roll, pitch):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
def reg(x, y):
    x = np.array(x); y = np.array(y); x -= x.mean(); y -= y.mean()
    return (x @ y) / (x @ x), (x @ y) / math.sqrt((x @ x) * (y @ y))
rows = [r for r in csv.DictReader(open(sys.argv[1])) if r["armed"] == "1" and r["alt"] not in ("nan", "") and float(r["alt"]) > 0.4]
for extra in (0, 90, 180, 270):
    E = []
    for r in rows:
        ro, pi = math.radians(float(r["roll"])), math.radians(float(r["pitch"]))
        vb = R(ro, pi).T @ np.array([float(r["e_fwd"]), float(r["e_right"]), float(r["alt"])])
        c, s = math.cos(math.radians(extra)), math.sin(math.radians(extra))
        E.append((float(r["t"]), ro, pi, R(ro, pi) @ np.array([c * vb[0] - s * vb[1], s * vb[0] + c * vb[1], vb[2]])))
    d = [(b[2] - a[2], b[3][0] - a[3][0], b[1] - a[1], b[3][1] - a[3][1]) for a, b in zip(E, E[1:]) if b[0] - a[0] < 0.1]
    bp, rp = reg([x[0] for x in d], [x[1] for x in d]); br, rr = reg([x[2] for x in d], [x[3] for x in d])
    print(f"cam_yaw usado + {extra:3d}: pitch {bp:+.2f} m/rad (r {rp:+.2f})   roll {br:+.2f} m/rad (r {rr:+.2f})")
