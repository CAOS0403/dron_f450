"""Time from touchdown to disarm and motor PWM in between, for the landings of parameter sets 1-3
(sessions 120-168).
Touchdown from analizar_vuelos_reales.contacto; disarm from the HEARTBEAT armed flag and motor outputs
from SERVO_OUTPUT_RAW of the linked recorder session. Usage: python3 -I post_contact.py REPO_ROOT"""
import sys, os, csv, glob, math, importlib.util
import numpy as np
ROOT = sys.argv[1]
spec = importlib.util.spec_from_file_location("avr", os.path.join(ROOT, "simulacion/tools/analizar_vuelos_reales.py"))
avr = importlib.util.module_from_spec(spec); spec.loader.exec_module(avr)
FOLDERS = [("vuelos_20261123_sesion120_132", "1"), ("vuelos_20261124_sesion133_136", "1"),
           ("vuelos_20261124_sesion137_147", "2"), ("vuelos_20261126_sesion148_168", "3")]
rd = lambda p: list(csv.DictReader(open(p, errors="replace")))
for F, SET in FOLDERS:
    car = os.path.join(ROOT, F, "dron_real"); info = avr.leer_consola(car)
    sess = {}
    for s in sorted(glob.glob(os.path.join(ROOT, F, "grabador", "sesion_*"))):
        try:
            att = rd(os.path.join(s, "ATTITUDE.csv")); hb = rd(os.path.join(s, "HEARTBEAT.csv")); so = rd(os.path.join(s, "SERVO_OUTPUT_RAW.csv"))
        except FileNotFoundError:
            continue
        if len(att) < 10:
            continue
        sess[os.path.basename(s)] = dict(
            ta=np.array([float(r["t_mono"]) for r in att]), roll=np.array([float(r["roll"]) for r in att]),
            pitch=np.array([float(r["pitch"]) for r in att]),
            th=np.array([float(r["t_mono"]) for r in hb]), armed=np.array([int(r["base_mode"]) & 128 > 0 for r in hb]),
            ts=np.array([float(r["t_mono"]) for r in so]),
            pwm=np.array([[float(r[f"servo{i}_raw"]) for i in range(1, 5)] for r in so]))
    for f in sorted(glob.glob(os.path.join(car, "aterrizaje_*.csv"))):
        a = avr.analizar(f, info)
        if not str(a.get("resultado", "")).startswith("aterriz"):
            continue
        r = rd(f); t = np.array([avr.fl(x["t"]) for x in r]); roll = np.array([avr.fl(x["roll"]) for x in r])
        best = None
        for k, d in sess.items():
            if t[0] < d["ta"][0] or t[-1] > d["ta"][-1]:
                continue
            m = np.isfinite(roll); e = np.sqrt(np.mean((np.interp(t[m], d["ta"], d["roll"]) - roll[m]) ** 2))
            if best is None or e < best[1]:
                best = (k, e)
        if not best:
            continue
        d = sess[best[0]]
        c = avr.contacto(t, [x["fase"] for x in r], np.array([avr.fl(x["vU"]) for x in r]), None, None)
        if not c:
            continue
        tc = t[c["i"]]
        j = np.where((d["th"] > tc) & ~d["armed"])[0]
        tdis = d["th"][j[0]] - tc if len(j) else math.nan
        m = (d["ts"] >= tc) & (d["ts"] <= tc + (tdis if math.isfinite(tdis) else 5))
        pwm = float(np.median(d["pwm"][m].mean(axis=1))) if m.any() else math.nan
        ma = (d["ta"] >= tc) & (d["ta"] <= tc + (tdis if math.isfinite(tdis) else 5) + 1)
        tilt = float(np.degrees(np.max(np.hypot(d["roll"][ma], d["pitch"][ma])))) if ma.any() else math.nan
        print(f"set {SET} {a['log']} {best[0]} e_xy {a.get('toque_exy_cm', math.nan):5.1f} cm  success {int(avr.exito(a))}  "
              f"contact->disarm {tdis:4.1f} s  median PWM {pwm:5.0f}  max tilt after contact {tilt:5.1f} deg")
