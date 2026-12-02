#!/usr/bin/env python3
"""Analiza vuelos del F450: sesiones del grabador (grabador_vuelo, 50 Hz) y, si se dan,
los CSV del script de control de Carlos (hover_*.csv).

Uso:
  python3 tools/analizar_vuelo_f450.py sesion_045 [sesion_043 ...] \
      [--hover hover_20261023_023510.csv ...] [--camara-ms 30] [--salida informe.txt]

Que saca (todo con el reloj del Pixhawk, columna tb_ms):
  1. Tiempo armado / en el aire por modo, PWM y throttle de hover, bateria.
  2. Vibracion: Z en el aire, clipping, y lo que veria MonitorAltura (aterrizaje_pd_ff.py)
     repitiendo la sesion: diferencia subida EKF - barometro y primera alarma.
  3. Respuesta de actitud objetivo -> medida (ATTITUDE_TARGET -> ATTITUDE): ganancia, fase
     y retraso equivalente por frecuencia (sirve cualquier modo; el vuelo de identificacion
     en ALT_HOLD con toques bruscos de roll/pitch da la mejor coherencia).
  4. Con --hover (tramos en GUIDED_NOGPS): alinea el CSV con el grabador por el roll,
     ajusta comando -> objetivo y comando -> actitud (retardo + primer orden), deteccion del
     pad con el pad en la imagen, prueba de la orientacion de la camara (cam_yaw) y
     ganancias PD propuestas para la planta e^(-Ts)/(s^2 (tau s + 1)).
Resultados del 12 nov (entrega 3): README seccion 11.7.
"""
import argparse
import glob
import math
import os
import sys

import numpy as np
import pandas as pd
from scipy.signal import csd, lfilter, welch

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))
MODOS = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 9: "LAND", 20: "GUIDED_NOGPS"}
DT = 0.02


# ---------------------------------------------------------------- lectura
def _leer(ses, nombre):
    p = os.path.join(ses, nombre + ".csv")
    if not os.path.exists(p):
        return None
    d = pd.read_csv(p)
    if "tb_ms" in d:
        d = d.dropna(subset=["tb_ms"]).drop_duplicates("tb_ms").sort_values("tb_ms")
    return d


def _euler(q0, q1, q2, q3):
    return (np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)),
            np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))


class Sesion:
    def __init__(self, ruta):
        self.ruta, self.nombre = ruta, os.path.basename(os.path.normpath(ruta))
        self.m = {n: _leer(ruta, n) for n in
                  ("ATTITUDE", "ATTITUDE_TARGET", "SERVO_OUTPUT_RAW", "VFR_HUD", "SCALED_PRESSURE",
                   "VIBRATION", "HEARTBEAT", "EKF_STATUS_REPORT", "BATTERY_STATUS", "SYS_STATUS")}
        a = self.m["ATTITUDE"]
        if a is None or len(a) < 100:
            raise SystemExit(f"{ruta}: sin ATTITUDE.csv")
        t = self.m["ATTITUDE_TARGET"]
        if t is not None:
            t["roll"], t["pitch"] = _euler(t.q_0, t.q_1, t.q_2, t.q_3)
        self._mono = a[["t_mono", "tb_ms"]].values
        self.tb = np.arange(a.tb_ms.iloc[0] / 1000, a.tb_ms.iloc[-1] / 1000, DT)
        g = pd.DataFrame({"tb": self.tb})
        for c in ("roll", "pitch"):
            g[c] = np.degrees(self._i(a, c))
            g["t_" + c] = np.degrees(self._i(t, c)) if t is not None else np.nan
        s = self.m["SERVO_OUTPUT_RAW"]
        g["pwm"] = self._i(s.assign(pwm=s[[f"servo{k}_raw" for k in (1, 2, 3, 4)]].mean(axis=1)), "pwm")
        hb = self.m["HEARTBEAT"]
        hb = hb[hb.type == 2]
        tbh = self.mono_a_tb(hb.t_mono.values) / 1000
        k = np.clip(np.searchsorted(tbh, self.tb) - 1, 0, len(hb) - 1)
        g["armado"] = ((hb.base_mode.values & 128) > 0)[k]
        g["modo"] = hb.custom_mode.values[k]
        ta = a.tb_ms.values / 1000
        j = np.clip(np.searchsorted(ta, self.tb), 1, len(ta) - 1)
        g["hueco"] = np.minimum(abs(ta[j] - self.tb), abs(ta[j - 1] - self.tb)) > 0.06
        v = self.m["VFR_HUD"]
        g["climb"] = self._i(v, "climb")
        g["throttle"] = self._i(v, "throttle")
        p = self.m["SCALED_PRESSURE"]
        if p is not None:
            pr = self._i(p, "press_abs")
            g["h_baro"] = 44330.0 * (1.0 - (pr / pr[0]) ** 0.190295)
        self.g = g
        self.aire = (g.armado & (g.pwm > 1550) & ~g.hueco).values

    def _i(self, d, col):
        return np.interp(self.tb, d.tb_ms.values / 1000, d[col].values)

    def mono_a_tb(self, tm):
        return np.interp(tm, self._mono[:, 0], self._mono[:, 1])


# ---------------------------------------------------------------- utilidades
def segmentos(mask, minimo):
    m = np.r_[False, mask, False].astype(int)
    d = np.diff(m)
    return [(i, j) for i, j in zip(np.where(d == 1)[0], np.where(d == -1)[0]) if j - i >= minimo]


def resp_frec(u, y, mask, nper=128):
    puu = pyu = pyy = 0.0
    for i, j in segmentos(mask, 2 * nper):
        uu, yy = u[i:j] - u[i:j].mean(), y[i:j] - y[i:j].mean()
        f, a = welch(uu, 1 / DT, nperseg=nper)
        _, b = csd(uu, yy, 1 / DT, nperseg=nper)
        _, c = welch(yy, 1 / DT, nperseg=nper)
        puu, pyu, pyy = puu + a * (j - i), pyu + b * (j - i), pyy + c * (j - i)
    if np.isscalar(puu) or not np.all(np.isfinite(pyu / puu)):
        return None
    return f, pyu / puu, abs(pyu) ** 2 / (puu * pyy)


def fopdt(u, y, mask, dt, Ts, taus, ventana=1.0):
    """y ~ K u(t-T)/(tau s + 1) + sesgo por ventana; condicion inicial = y medida."""
    n = int(ventana / dt)
    ini = [i for i in range(0, len(u) - n, n // 2) if mask[i:i + n].all()]
    if not ini:
        return None
    mejor = None
    for T in Ts:
        d = int(round(T / dt))
        ud = np.r_[np.full(d, u[0]), u[:len(u) - d]] if d else u
        for tau in taus:
            a = math.exp(-dt / tau)
            k = np.arange(n)
            A = np.zeros((len(ini) * n, 1 + len(ini)))
            Y = np.zeros(len(ini) * n)
            for w, i0 in enumerate(ini):
                yy = y[i0:i0 + n]
                A[w * n:(w + 1) * n, 0] = lfilter([0, 1 - a], [1, -a], ud[i0:i0 + n])
                A[w * n:(w + 1) * n, 1 + w] = 1 - a ** k
                Y[w * n:(w + 1) * n] = yy - yy[0] * a ** k
            sol, *_ = np.linalg.lstsq(A, Y, rcond=None)
            r = Y - A @ sol
            if mejor is None or r @ r < mejor[0]:
                var = sum(np.var(y[i0:i0 + n]) * n for i0 in ini)
                mejor = (r @ r, T, tau, sol[0], 1 - (r @ r) / var, len(ini))
    return dict(T=mejor[1], tau=mejor[2], K=mejor[3], r2=mejor[4], ventanas=mejor[5])


def margen(Kp, Kd, tau, T):
    w = np.logspace(-2, 2, 20000)
    L = (Kp + 1j * w * Kd) * np.exp(-1j * w * T) / ((1j * w) ** 2 * (1j * w * tau + 1))
    i = np.where(np.diff(np.sign(abs(L) - 1)))[0]
    if not len(i):
        return math.nan, math.nan
    return w[i[0]], (180 + np.degrees(np.angle(L[i[0]])) + 180) % 360 - 180


def polos(Kp, Kd, tau, T, n=3):
    f = math.factorial
    c = [f(2 * n - k) * f(n) / (f(2 * n) * f(k) * f(n - k)) for k in range(n + 1)]
    num = np.array([c[k] * (-T) ** k for k in range(n + 1)])[::-1]
    den = np.array([c[k] * T ** k for k in range(n + 1)])[::-1]
    p = np.roots(np.polyadd(np.polymul(np.polymul([1, 0, 0], [tau, 1]), den),
                            np.polymul([Kd, Kp], num)))
    p = p[abs(p) < 30]
    z = [-x.real / abs(x) for x in p if abs(x.imag) > 1e-6]
    return (min(z) if z else 1.0), max(x.real for x in p)


def ganancias(tau, T):
    mejor = None
    for kp in np.arange(0.2, 1.6, 0.02):
        for kd in np.arange(0.4, 2.4, 0.04):
            z, re = polos(kp, kd, tau, T)
            if z >= 0.5 and (mejor is None or re < mejor[0]):
                mejor = (re, kp, kd, z)
    return mejor


# ---------------------------------------------------------------- secciones
def resumen(s, out):
    g, aire = s.g, s.aire
    modos = {MODOS.get(k, k): (aire & (g.modo.values == k)).sum() * DT for k in np.unique(g.modo)}
    out(f"\n=== {s.nombre}: armado {g.armado.sum() * DT:.0f} s, en el aire {aire.sum() * DT:.0f} s "
        f"({', '.join(f'{k} {v:.0f} s' for k, v in modos.items() if v > 0)})")
    if aire.sum():
        out(f"  hover: PWM medio {np.median(g.pwm[aire]):.0f} us, VFR_HUD.throttle "
            f"{np.median(g.throttle[aire]):.0f} %")
    b = s.m["BATTERY_STATUS"]
    if b is not None and "voltages_0" in b and aire.sum():
        v = np.interp(s.tb, b.tb_ms.values / 1000, b.voltages_0.replace(65535, np.nan).values / 1000)
        v = v[aire & np.isfinite(v)]
        if len(v):
            out(f"  bateria en el aire: {np.percentile(v, 99):.2f} -> {np.percentile(v, 1):.2f} V (p99/p1)")


def vibracion(s, out, args):
    from aterrizaje_pd_ff import MonitorAltura, Historial
    v = s.m["VIBRATION"]
    if v is None:
        out("  (sin VIBRATION)")
        return
    tb = v.tb_ms.values / 1000
    vz = v.vibration_z.values
    cl = v[["clipping_0", "clipping_1", "clipping_2"]].sum(axis=1).values
    aire_v = np.interp(tb, s.tb, s.aire.astype(float)) > 0.5
    if aire_v.sum():
        out(f"  vibracion Z en el aire: mediana {np.median(vz[aire_v]):.1f}, p95 "
            f"{np.percentile(vz[aire_v], 95):.1f}, max {vz[aire_v].max():.1f} m/s^2; clipping "
            f"+{cl[aire_v].max() - cl[aire_v].min():.0f}")

    # repetir la sesion con MonitorAltura (los mismos umbrales que aterrizaje_pd_ff.py)
    class Veh:
        pass
    veh = Veh()
    veh.pos = Historial(n=100)
    veh.baro, veh.vib, veh.ekf_var = [], [], []
    mon = MonitorAltura(veh, dif=args.mon_dif, clip=args.mon_clip, var=args.mon_var, vib=args.mon_vib)
    g = s.g
    e = s.m["EKF_STATUS_REPORT"]
    te = s.mono_a_tb(e.t_mono.values) / 1000 if e is not None else np.array([])
    ib = iv = ie = 0
    vr = np.full(len(g), np.nan)
    fallas_t = []
    for i, t in enumerate(s.tb):
        veh.pos.agregar(t, [0, 0, 0, 0, 0, -g.climb.values[i]])
        if "h_baro" in g and i % 2 == 0:
            veh.baro.append((t, g.h_baro.values[i]))
        while iv < len(tb) and tb[iv] <= t:
            veh.vib.append((tb[iv], vz[iv], cl[iv]))
            iv += 1
        while e is not None and ie < len(te) and te[ie] <= t:
            veh.ekf_var.append((te[ie], e.pos_vert_variance.values[ie], e["flags"].values[ie]))
            ie += 1
        veh.baro = veh.baro[-60:]
        veh.vib = veh.vib[-80:]
        veh.ekf_var = veh.ekf_var[-20:]
        if s.aire[i] and i % 2 == 0:
            f, _ = mon.revisar(t)
            vr[i] = mon.dif
            if f:
                fallas_t.append((t, f))
    d = np.abs(vr[np.isfinite(vr)])
    if len(d):
        out(f"  |subida EKF - subida barometro| (1 s) en el aire: mediana {np.median(d):.2f}, p99 "
            f"{np.percentile(d, 99):.2f}, max {d.max():.2f} m/s (umbral {args.mon_dif})")
    if fallas_t:
        despegues = [s.tb[i] for i, _ in segmentos(s.aire, 25)]
        t1, f1 = fallas_t[0]
        dd = [t1 - x for x in despegues if x <= t1]
        out(f"  MonitorAltura: {len(fallas_t)} revisiones con falla; la primera "
            f"{min(dd) if dd else math.nan:.1f} s despues de despegar: {'; '.join(f1)}")
    else:
        out("  MonitorAltura: sin fallas en esta sesion")


def actitud(s, out):
    g, aire = s.g, s.aire
    if g.t_roll.isna().all():
        return
    for ax in ("roll", "pitch"):
        r = resp_frec(np.radians(g["t_" + ax].values), np.radians(g[ax].values), aire)
        if r is None:
            out(f"  {ax}: tramos en el aire demasiado cortos")
            continue
        f, H, coh = r
        filas = []
        for fq in (0.5, 1.0, 2.0, 3.0, 4.0):
            k = int(np.argmin(abs(f - fq)))
            ph = np.angle(H[k])
            filas.append(f"{f[k]:.1f} Hz |H| {abs(H[k]):.2f} {np.degrees(ph):+.0f} grados "
                         f"({-ph / (2 * np.pi * f[k]) * 1000:.0f} ms, coh {coh[k]:.2f})")
        out(f"  objetivo -> {ax}: " + " | ".join(filas))


def hover(s, ruta, out, args, acum):
    if os.path.getsize(ruta) < 200:
        return
    h = pd.read_csv(ruta)
    if not {"t", "roll", "pitch", "roll_cmd", "pitch_cmd", "sending", "armed", "id"} <= set(h.columns):
        return
    nombre = os.path.basename(ruta)
    a = s.m["ATTITUDE"]
    am, ar = a.t_mono.values, np.degrees(a.roll.values)
    ht, hr = h.t.values, h.roll.values
    # alinear: el roll del CSV es el ATTITUDE que recibio el script (mismo reloj monotonico)
    mejor = None
    if ht[-1] - ht[0] > am[-1] - am[0]:
        return
    for paso, rango in ((0.5, None), (0.002, 0.6)):
        cands = np.arange(am[0] - ht[0] - 5, am[-1] - ht[-1] + 5, paso) if rango is None else \
            np.arange(mejor[1] - rango, mejor[1] + rango, paso)
        if not len(cands):
            return
        for off in cands:
            e = np.mean((np.interp(ht + off, am, ar) - hr) ** 2)
            if mejor is None or e < mejor[0]:
                mejor = (e, off)
    if mejor is None or math.sqrt(mejor[0]) > 0.5:
        return                                  # el CSV no es de esta sesion
    off = mejor[1]
    env = (h.sending.values == 1) & (h.armed.values == 1)     # en vuelo (no el banco)
    out(f"  {nombre}: alineado (rms {math.sqrt(mejor[0]):.2f} grados), {env.sum() / 58.8:.1f} s "
        "mandando")
    if env.sum() > 60:
        dt = 0.01
        g = np.arange(ht[env][0] + off - 2, ht[env][-1] + off + 2, dt)
        snd = np.interp(g, ht + off, env.astype(float)) > 0.5
        t = s.m["ATTITUDE_TARGET"]
        for ax in ("roll", "pitch"):
            u = np.interp(g, ht + off, h[ax + "_cmd"].values)
            yo = np.degrees(np.interp(g, t.t_mono.values, t[ax].values))
            ya = np.degrees(np.interp(g, am, a[ax].values))
            fo = fopdt(u, yo, snd, dt, np.arange(0, 0.25, 0.01), np.r_[0.02:0.3:0.01])
            fa = fopdt(u, ya, snd, dt, np.arange(0, 0.25, 0.01), np.r_[0.02:0.4:0.01])
            if fo and fa:
                out(f"    {ax}: comando -> objetivo T {fo['T']:.2f} s, tau {fo['tau']:.2f} s, K "
                    f"{fo['K']:.2f} (r2 {fo['r2']:.2f}) | comando -> actitud T {fa['T']:.2f} s, "
                    f"tau {fa['tau']:.2f} s, K {fa['K']:.2f} (r2 {fa['r2']:.2f})")
                if fa["r2"] > 0.6 and 0.5 < fa["K"] < 2.0:
                    acum["act"].append((fa["T"], fa["tau"]))
    # deteccion con el pad en la imagen (huecos <= 15 cuadros)
    arm = h.armed.values == 1
    det = h.id.notna().values & arm
    idx = np.where(det)[0]
    vista = np.zeros(len(h), bool)
    for i, j in zip(idx[:-1], idx[1:]):
        if j - i <= 15:
            vista[i:j + 1] = True
    if vista.sum():
        w = np.hypot(np.gradient(h.roll.values, ht), np.gradient(h.pitch.values, ht))
        acum["vista"] += int(vista.sum())
        acum["det"] += int(det[vista].sum())
        acum["rapido"] += int((vista & (w > 40)).sum())
        acum["det_rapido"] += int((det & vista & (w > 40)).sum())
    # orientacion de la camara: con la correcta, el error nivelado no cambia al inclinarse
    hh = h[arm & h.id.notna().values]
    if len(hh) > 200 and {"e_fwd", "e_right", "alt"} <= set(h.columns):
        r, p = np.radians(hh.roll.values), np.radians(hh.pitch.values)
        E = hh[["e_fwd", "e_right", "alt"]].values
        yaw_usado = args.cam_yaw_csv

        def Rr(x):
            c, s_ = math.cos(x), math.sin(x)
            return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])

        def Rp(x):
            c, s_ = math.cos(x), math.sin(x)
            return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])
        V = np.array([Rr(x).T @ Rp(y).T @ e for x, y, e in zip(r, p, E)])
        c0, s0 = math.cos(math.radians(yaw_usado)), math.sin(math.radians(yaw_usado))
        img = np.c_[c0 * V[:, 0] + s0 * V[:, 1], -s0 * V[:, 0] + c0 * V[:, 1], V[:, 2]]
        ok = np.diff(hh.t.values) < 0.05
        filas = []
        for yaw in (0, 90, 180, 270):
            c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            vb = np.c_[c * img[:, 0] - s_ * img[:, 1], s_ * img[:, 0] + c * img[:, 1], img[:, 2]]
            L = np.array([Rp(y) @ Rr(x) @ v for x, y, v in zip(r, p, vb)])
            kp = np.polyfit(np.diff(p)[ok], np.diff(L[:, 0])[ok], 1)[0]
            kr = np.polyfit(np.diff(r)[ok], np.diff(L[:, 1])[ok], 1)[0]
            filas.append(f"{yaw}: {kp:+.2f}/{kr:+.2f}")
        out(f"    cam_yaw (pendiente error/angulo pitch/roll [m/rad], la buena ~0): " + "  ".join(filas))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sesiones", nargs="+", help="carpetas sesion_NNN del grabador")
    ap.add_argument("--hover", nargs="*", default=[], help="CSV del script de Carlos (hover_*.csv)")
    ap.add_argument("--cam-yaw-csv", type=float, default=0.0,
                    help="cam_yaw con el que se calcularon e_fwd/e_right en los CSV")
    ap.add_argument("--camara-ms", type=float, default=30.0,
                    help="retraso de la vision (exposicion + deteccion + medio cuadro) [ms]")
    ap.add_argument("--mon-dif", type=float, default=2.0)
    ap.add_argument("--mon-clip", type=float, default=20)
    ap.add_argument("--mon-var", type=float, default=0.5)
    ap.add_argument("--mon-vib", type=float, default=30.0)
    ap.add_argument("--salida", default=None, help="guardar el informe en este archivo")
    args = ap.parse_args()
    lineas = []

    def out(txt):
        print(txt, flush=True)
        lineas.append(txt)

    acum = dict(act=[], vista=0, det=0, rapido=0, det_rapido=0)
    hovers = [p for pat in args.hover for p in sorted(glob.glob(pat))]
    for ruta in args.sesiones:
        s = Sesion(ruta)
        resumen(s, out)
        vibracion(s, out, args)
        actitud(s, out)
        for hcsv in hovers:
            hover(s, hcsv, out, args, acum)
    if acum["vista"]:
        out(f"\nDeteccion con el pad en la imagen: {acum['det'] / acum['vista']:.0%} de "
            f"{acum['vista'] / 58.8:.0f} s; con velocidad angular > 40 grados/s: "
            f"{acum['det_rapido'] / max(acum['rapido'], 1):.0%}")
    if acum["act"]:
        T = float(np.median([x[0] for x in acum["act"]])) + args.camara_ms / 1000
        tau = float(np.median([x[1] for x in acum["act"]]))
        out(f"\nPlanta horizontal: T = {T:.2f} s (comando -> actitud + vision), tau = {tau:.2f} s")
        for nom, kp, kd in (("aterrizaje_pd_ff (wn 0.8, zeta 1.0)", 0.64, 1.6),
                            ("wn 0.75, zeta 0.8", 0.5625, 1.2), ("Kp 2.0 / Kd 1.5", 2.0, 1.5)):
            wc, mf = margen(kp, kd, tau, T)
            z, re = polos(kp, kd, tau, T)
            out(f"  {nom:36s} Kp {kp:.2f} Kd {kd:.2f}: margen de fase {mf:4.0f} grados, "
                f"zeta min {z:.2f}, polo mas lento {re:+.2f} 1/s")
        out("  OJO: este ajuste solo vale si el tramo tiene comandos grandes (una entrada con error, "
            "toques del piloto). En un hover estable en lazo cerrado, la perturbacion domina y el "
            "ajuste sale sesgado (13 nov: K ~1.9 y tau 0.38 s ficticios con comandos de +-1 grado).")
        g = ganancias(tau, T)
        if g:
            re, kp, kd, z = g
            out(f"  propuesta (zeta >= 0.5, polo mas lento lo mas rapido): Kp {kp:.2f}, Kd {kd:.2f} "
                f"(wn {math.sqrt(kp):.2f}, zeta {kd / (2 * math.sqrt(kp)):.2f})")
    if args.salida:
        with open(args.salida, "w") as f:
            f.write("\n".join(lineas) + "\n")


if __name__ == "__main__":
    main()
