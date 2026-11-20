#!/usr/bin/env python3
"""Analisis de los vuelos del 12-nov (sesion_051 del grabador): hover a 1 m y aterrizaje.
Uso: python3 an_vuelo_12nov.py CARPETA_sesion_051
- Tramos GUIDED_NOGPS / LAND (HEARTBEAT.custom_mode 20 / 9).
- Respuesta de actitud: ajuste objetivo (ATTITUDE_TARGET) -> medido (ATTITUDE) como
  retraso puro + primer orden, por busqueda en malla (minimo error cuadratico).
- Hover: PWM, throttle, corriente, voltaje, vibracion.
"""
import csv, sys, math
import numpy as np
d = sys.argv[1]
def rd(name, cols):
    r = list(csv.DictReader(open(f"{d}/{name}.csv")))
    out = {c: np.array([float(x[c]) if x[c] not in ("", "None") else np.nan for x in r]) for c in ["t_mono"] + cols}
    return out
hb = rd("HEARTBEAT", ["custom_mode", "base_mode", "type"])
ok = hb["type"] == 2
tm, mode, armed = hb["t_mono"][ok], hb["custom_mode"][ok], (hb["base_mode"][ok].astype(int) & 128) > 0
segs = []
for i in range(len(tm)):
    k = (int(mode[i]), bool(armed[i]))
    if not segs or segs[-1][0] != k: segs.append([k, tm[i], tm[i]])
    segs[-1][2] = tm[i]
NOM = {0: "STABILIZE", 2: "ALT_HOLD", 9: "LAND", 20: "GUIDED_NOGPS"}
print("Tramos armados:")
for k, a, b in segs:
    if k[1]: print(f"  {NOM.get(k[0], k[0]):13s} {a:8.1f} -> {b:8.1f}  ({b - a:5.1f} s)")
att = rd("ATTITUDE", ["roll", "pitch", "yaw"])
tg = rd("ATTITUDE_TARGET", ["q_0", "q_1", "q_2", "q_3", "thrust"])
q0, q1, q2, q3 = (tg[f"q_{i}"] for i in range(4))
tr = np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 ** 2 + q2 ** 2)))
tp = np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))
sv = rd("SERVO_OUTPUT_RAW", [f"servo{i}_raw" for i in range(1, 5)])
vh = rd("VFR_HUD", ["throttle", "alt", "climb"])
ss = rd("SYS_STATUS", ["voltage_battery", "current_battery"])
vb = rd("VIBRATION", ["vibration_x", "vibration_y", "vibration_z", "clipping_0"])
def fit(t, u, y):
    """y ~ primer orden(tau) de u retrasado d. Devuelve (d, tau, ganancia, R2)."""
    dt = 0.01
    ti = np.arange(t[0], t[-1], dt)
    best = None
    for dd in np.arange(0, 0.31, 0.01):
        ud = np.interp(ti - dd, *u)
        yi = np.interp(ti, *y)
        for tau in (0.0, 0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.2, 0.25, 0.3, 0.4):
            if tau == 0: x = ud
            else:
                a = dt / (tau + dt); x = np.empty_like(ud); x[0] = ud[0]
                for i in range(1, len(ud)): x[i] = x[i - 1] + a * (ud[i] - x[i - 1])
            x0, y0 = x - x.mean(), yi - yi.mean()
            g = float(x0 @ y0 / (x0 @ x0)); r2 = 1 - float(((y0 - g * x0) ** 2).sum() / (y0 ** 2).sum())
            if best is None or r2 > best[3]: best = (dd, tau, g, r2)
    return best
for k, a, b in segs:
    if not (k[1] and k[0] == 20 and b - a > 5): continue
    print(f"\nGUIDED_NOGPS {a:.1f}->{b:.1f} ({b - a:.1f} s)")
    a2, b2 = a + 1.5, b - 0.5
    for nom, tt, mm in (("roll", tr, "roll"), ("pitch", tp, "pitch")):
        m = (tg["t_mono"] >= a2) & (tg["t_mono"] <= b2); m2 = (att["t_mono"] >= a2 - 1) & (att["t_mono"] <= b2 + 1)
        dd, tau, g, r2 = fit(tg["t_mono"][m], (tg["t_mono"][m], tt[m]), (att["t_mono"][m2], np.degrees(att[mm][m2])))
        print(f"  {nom:5s}: retraso {dd * 1000:.0f} ms + primer orden tau {tau * 1000:.0f} ms, ganancia {g:.2f}, R2 {r2:.2f}"
              f"   (objetivo sd {np.std(tt[m]):.2f} deg, medido sd {np.std(np.degrees(att[mm][m2])):.2f} deg)")
    m = (sv["t_mono"] >= a2) & (sv["t_mono"] <= b2)
    pw = np.array([sv[f"servo{i}_raw"][m] for i in range(1, 5)])
    print("  PWM medio por motor (SERVO1..4):", np.round(pw.mean(axis=1)).astype(int), " promedio", int(pw.mean()), " sd", int(pw.mean(axis=0).std()))
    m = (vh["t_mono"] >= a2) & (vh["t_mono"] <= b2); print(f"  VFR_HUD.throttle medio {vh['throttle'][m].mean():.1f} %   climb sd {vh['climb'][m].std():.3f} m/s")
    m = (ss["t_mono"] >= a2) & (ss["t_mono"] <= b2); print(f"  bateria {ss['voltage_battery'][m].mean() / 1000:.2f} V (min {ss['voltage_battery'][m].min() / 1000:.2f})   corriente {ss['current_battery'][m].mean() / 100:.1f} A (max {ss['current_battery'][m].max() / 100:.1f})")
    m = (vb["t_mono"] >= a2) & (vb["t_mono"] <= b2); print(f"  vibracion x/y/z media {vb['vibration_x'][m].mean():.1f}/{vb['vibration_y'][m].mean():.1f}/{vb['vibration_z'][m].mean():.1f}  z max {vb['vibration_z'][m].max():.1f}  clipping +{int(vb['clipping_0'][m].max() - vb['clipping_0'][m].min())}")
for k, a, b in segs:
    if k[1] and k[0] == 9:
        m = (sv["t_mono"] >= a - 0.5) & (sv["t_mono"] <= b + 0.5)
        print(f"\nLAND {a:.1f}->{b:.1f}: PWM promedio cada 0.5 s:", [int(np.mean([sv[f'servo{i}_raw'][m & (sv['t_mono'] >= x) & (sv['t_mono'] < x + 0.5)].mean() for i in range(1, 5)])) for x in np.arange(a - 0.5, b + 0.5, 0.5)])
