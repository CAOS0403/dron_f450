#!/usr/bin/env python3
"""Simulador simple para probar aterrizaje_logic.py con el pad en movimiento (no es el SITL).

Modelo: dron = doble integrador en X-Y (a = g*tan(angulo)), con el angulo siguiendo al comando con
retraso puro + primer orden (total ~0.27 s, medido el 12-nov), perturbacion aleatoria de aceleracion,
camara a 55 Hz con ruido y campo de vision real (fx 1126, 1280x800, eje corto hacia adelante),
ID 1 de 18 cm visible si cabe entero y altura >= 0.36 m, ID 2 de 2 cm si altura < 1.1 m.
Uso: python3 sim_aterrizaje.py [--amp 0.15] [--frec 0.3] [--n 40] [--eje fwd|right] [--viejo]
"""
import argparse
import math
import sys

import numpy as np

sys.path.insert(0, ".")
from pdff import PDFF  # noqa: E402
from aterrizaje_logic import Aterrizador, Cfg  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--amp", type=float, default=0.15)
p.add_argument("--frec", type=float, default=0.3)
p.add_argument("--eje", default="fwd")
p.add_argument("--n", type=int, default=40)
p.add_argument("--alt0", type=float, default=1.5)
p.add_argument("--ruido-acc", type=float, default=0.10, help="perturbacion (0.10 da sd ~5 cm en hover, como el real) (m/s^2 rms)")
p.add_argument("--retraso", type=float, default=0.12)
p.add_argument("--tau", type=float, default=0.15)
p.add_argument("--tmax", type=float, default=60.0)
p.add_argument("--verbose", action="store_true")
p.add_argument("--set", action="append", default=[], help="campo=valor de Cfg")
a = p.parse_args()
G, DT, HF, HR = 9.81, 1 / 55, 400 / 1126, 640 / 1126
WN, ZE = 4.0, 0.33


def una(seed):
    rng = np.random.default_rng(seed)
    cfg = Cfg()
    for s in a.set:
        k, v = s.split("="); setattr(cfg, k, float(v))
    pd = PDFF(kp=cfg.kp, kd=cfg.kd, max_deg=cfg.max_deg)
    at = Aterrizador(cfg, pd)
    pos = rng.normal(0, 0.12, 2); vel = np.zeros(2); ang = np.zeros(2)       # [adelante, derecha]; ang = [a_fwd, a_right] en m/s^2 equivalente
    alt, vz, wz = a.alt0, 0.0, 0.0
    vbuf = [0.0] * int(0.3 / DT)
    fase0 = rng.uniform(0, 2 * math.pi)
    buf = [(0.0, 0.0)] * max(1, int(a.retraso / DT))
    dist = np.zeros(2)
    alt_f, vz_f = alt, 0.0
    at.reset(0.0, alt)
    t, landed, t_land, hist = 0.0, None, None, []
    lost_total = 0.0
    alt_seg = []
    while t < a.tmax:
        w = 2 * math.pi * a.frec
        pad = np.zeros(2); padv = np.zeros(2)
        i = 0 if a.eje == "fwd" else 1
        pad[i] = a.amp * math.sin(w * t + fase0); padv[i] = a.amp * w * math.cos(w * t + fase0)
        e_true = pad - pos
        # visibilidad
        def cabe(h): return abs(e_true[0]) + h < HF * alt and abs(e_true[1]) + h < HR * alt
        v1 = alt >= 0.36 and cabe(0.09)
        v2 = alt < 1.1 and cabe(0.012) and rng.random() < (0.9 if alt < 0.6 else 0.6)
        seen = (v1 or v2) and landed is None
        if landed is None:
            if seen:
                e = e_true + rng.normal(0, 0.0015, 2)
                am = alt + rng.normal(0, 0.005)
                new = alt_f + 0.4 * (am - alt_f); vz_f += 0.3 * ((new - alt_f) / DT - vz_f); alt_f = new
                roll, pitch, thr, land, why = at.update(t, e, alt_f, vz_f, a_dron=None if cfg.ff == 0 else ang + rng.normal(0, 0.05, 2))
            else:
                lost_total += DT
                roll, pitch, thr, land, why = at.update(t, None, alt_f, vz_f)
            if at.fase == "SEGUIR":
                alt_seg.append(alt)
            if land:
                landed, t_land = why, t
            vcmd = (thr - 0.5) * 2 * (2.5 if thr > 0.5 else 1.5)
            acmd = (-G * math.tan(math.radians(pitch)), G * math.tan(math.radians(roll)))
        else:
            vcmd, acmd = -0.5, (0.0, 0.0)                       # LAND: baja recto y nivelado
        buf.append(acmd); ad = np.array(buf.pop(0))
        ang += DT / a.tau * (ad - ang)
        dist += DT / 1.0 * (-dist) + math.sqrt(2 * DT / 1.0) * a.ruido_acc * rng.normal(0, 1, 2)
        vel += (ang + dist) * DT; pos += vel * DT
        # respuesta vertical identificada con los vuelos del 13-nov: retraso 0.3 s + primer orden 0.8 s,
        # mas una perturbacion lenta (efecto suelo, bateria): ~0.06 m/s rms
        vbuf.append(vcmd); vd = vbuf.pop(0)
        if landed is not None and at.fase != "TOQUE":
            vd = vcmd
        wz += DT / 2.0 * (-wz) + math.sqrt(2 * DT / 2.0) * 0.06 * rng.normal()
        vz += DT / 0.8 * (vd + wz - vz); alt += vz * DT
        if a.verbose and int(t / DT) % 14 == 0:
            print(f"{t:5.1f} {at.fase:11s} alt {alt:.2f} e ({e_true[0]:+.2f},{e_true[1]:+.2f}) seen {int(seen)} landed {landed is not None}")
        if alt <= 0.057:
            return dict(ok=landed is not None or at.fase == "TOQUE", t=t, off=float(np.hypot(*e_true)), vrel=float(np.hypot(*(padv - vel))), vz=float(-vz), seg=(float(np.min(alt_seg)), float(np.max(alt_seg))) if alt_seg else (np.nan, np.nan),
                        n_re=at.n_reenganches, alt_land=None, why=landed, lost=lost_total)
        t += DT
    return dict(ok=False, t=t, off=float("nan"), vrel=float("nan"), n_re=at.n_reenganches, why="tiempo agotado en " + at.fase, lost=lost_total)


res = [una(s) for s in range(a.n)]
ok = [r for r in res if r["ok"]]
off = np.array([r["off"] for r in ok]) * 100
print(f"amp {a.amp} m  frec {a.frec} Hz  eje {a.eje}: aterrizo {len(ok)}/{a.n}"
      + (f" | tiempo medio {np.mean([r['t'] for r in ok]):.1f} s (max {np.max([r['t'] for r in ok]):.0f})"
         f" | error al tocar: mediana {np.median(off):.1f} cm, p90 {np.percentile(off, 90):.1f}, max {off.max():.1f}"
         f" | dentro de 5 cm {100 * np.mean(off < 5):.0f}%, de 9 cm {100 * np.mean(off < 9):.0f}%"
         f" | reenganches medios {np.mean([r['n_re'] for r in ok]):.1f}"
         f" | vel. vertical al tocar: media {np.mean([r['vz'] for r in ok]):.2f} m/s, max {np.max([r['vz'] for r in ok]):.2f}" if ok else ""))
sg = np.array([r["seg"] for r in ok]) if ok else np.zeros((1, 2))
print(f"   altura en SEGUIR: minima media {np.nanmean(sg[:, 0]):.2f} m, maxima media {np.nanmean(sg[:, 1]):.2f} m")
ciegos = sum("fuera de imagen" in (r["why"] or "") for r in ok)
print(f"   LAND por pad fuera de imagen: {ciegos}; sin aterrizar: {[r['why'] for r in res if not r['ok']][:3]}")
