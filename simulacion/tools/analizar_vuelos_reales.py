#!/usr/bin/env python3
"""Inventario y metricas de los vuelos del F450 (logs_real/ de aterrizaje_real.py o aterrizaje_f450.py)
con las mismas recetas aplicables a los logs de Gazebo (campana B4/B5).

Complementa a tools/comparar_vuelo_sim.py (actitud, perturbacion horizontal, deteccion, latencias):
aqui va lo que ese informe no cubre o no puede medir bien en el vuelo.

  1. Inventario por intento: carpeta, log, etiqueta y linea de comandos (consola), modo (fase / tiempo
     real), version de la capa de tiempo real (columna rt_lim_vz = ajustes del 23 nov; DESARMO en la
     consola = punto 9), detector (IDs 1-2 o anillo), resultado, tiempo, abortos.
  2. Movimiento de la plataforma MEDIDO (no la etiqueta): Z del pad = altura del dron (integral de la vz
     del EKF, columna pU) - h_cam * cos(roll) cos(pitch), solo en cuadros con deteccion nueva y h_cam >
     0.12 m. Se quita la tendencia lineal (deriva de la integral). Da: desviacion en la banda 0.15-1 Hz,
     semiperiodos por cruces por cero (suavizado 0.25 s, semiperiodos >= 0.6 s), frecuencia equivalente
     por ciclo y |vz| p95. La correlacion con el movimiento del dron dice si la estimacion esta
     contaminada por el error de la vz del EKF.
  3. Contacto (receta de vuelos_20261124_sesion133_136/analisis/metricas.py): toque = desde que, en el
     compromiso, la vU del EKF queda en |vU| < 0.08 m/s hasta el final; vU de toque = la minima en los
     0.3 s previos. Se agrega la vz del pad medida (item 2) en esos 0.3 s: v_rel_toque = vU - vz_pad.
  4. Respuesta vertical comando -> dron: vcU (lo que manda el script) -> vU del EKF, ajuste retardo T +
     primer orden tau + ganancia K por ventanas de 4 s con el script mandando (r2 > 0.5).
  5. Saltos de h_cam al cambiar de marcador (ID1 <-> ID2 <-> anillo).

Uso:
  python3 tools/analizar_vuelos_reales.py vuelo CARPETA [CARPETA ...] [--csv salida.csv]
  python3 tools/analizar_vuelos_reales.py sim CARPETA_B4 [...]     (Gazebo: tambien usa gt_*)
Los datos de vuelo son de otros: leer con `python3 -I`.
"""
import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np
from scipy.signal import lfilter

ANILLO = {str(i) for i in range(10, 18)}


def fl(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


def col(r, k):
    return np.array([fl(x.get(k, "")) for x in r])


def leer_consola(carpeta):
    """{nombre del log: dict(etiqueta, linea, detector, resultado, t, abortos, desarmo)}."""
    info = {}
    for f in sorted(glob.glob(os.path.join(carpeta, "consola_*.txt"))):
        txt = open(f, errors="replace").read()
        linea = (re.findall(r"Linea de comandos: (.*)", txt) or [""])[0]
        det = (re.findall(r"DETECTOR: (.*)", txt) or ["IDs 1 y 2 (simulacion)"])[0]
        # una consola puede tener varios intentos: partir por "Log: .../aterrizaje_X.csv" de la cabecera
        bloques = re.split(r"(?=Control: PD)", txt)
        for b in bloques:
            m = re.search(r"aterrizaje_(\d{8}_\d{6})\.csv", b)
            if not m:
                continue
            k = m.group(1)
            res = re.findall(r"Resultado:\s+(\S+)", b)
            ta = re.findall(r"Tiempo de aterrizaje:\s+([\d.]+)", b)
            ab = re.findall(r"Abortos:\s+(\d+)", b)
            et = re.findall(r"--etiqueta (.*)", linea)
            info[k] = dict(consola=os.path.basename(f), linea=linea, etiqueta=et[0] if et else "",
                           detector="anillo" if "anillo" in det else "IDs 1-2",
                           resultado=res[0] if res else "", t=fl(ta[0]) if ta else math.nan,
                           abortos=int(ab[0]) if ab else -1, desarmo=int("DESARMO" in b),
                           modo="tiempo_real" if "tiempo_real" in b.split("\n")[0] else "fase")
    return info


def plataforma(t, pU, hc, roll, pitch):
    """Z del pad medida por camara + vz del EKF. Devuelve (tg, z suavizada) o None."""
    nueva = np.r_[False, (hc[1:] != hc[:-1]) & np.isfinite(hc[1:])] & (hc > 0.12)
    if nueva.sum() < 60:
        return None
    rr = np.radians(roll) if np.nanmax(np.abs(roll)) > 3.2 else roll
    pp = np.radians(pitch) if np.nanmax(np.abs(pitch)) > 3.2 else pitch
    tt = t[nueva]
    z = pU[nueva] - hc[nueva] * np.cos(rr[nueva]) * np.cos(pp[nueva])
    ok = np.isfinite(z)
    tt, z = tt[ok], z[ok]
    if len(tt) < 60 or tt[-1] - tt[0] < 3.0:
        return None
    tg = np.arange(tt[0], tt[-1], 0.05)
    zg = np.interp(tg, tt, z)
    zg = zg - np.polyval(np.polyfit(tg, zg, 1), tg)
    zs = np.convolve(zg, np.ones(5) / 5, "same")
    return tg, zs, zg, tt, z


def banda(y, dt=0.05, f1=0.15, f2=1.0):
    Y = np.fft.rfft(y)
    F = np.fft.rfftfreq(len(y), dt)
    Y[(F < f1) | (F > f2)] = 0
    return np.fft.irfft(Y, len(y))


def resp_vertical(t, vc, v, fase, dt=0.02):
    """Ajuste vc -> v: v' = (K vc(t-T) - v)/tau en ventanas de 4 s con el script mandando."""
    res = []
    activo = np.array([f in ("alinear", "descenso", "compromiso", "espera", "sincronia") for f in fase])
    i = 0
    n = len(t)
    while i < n:
        if not activo[i]:
            i += 1
            continue
        j = i
        while j < n and activo[j] and j - i < int(4.0 / dt):
            j += 1
        if j - i >= int(3.0 / dt):
            tw = np.arange(t[i], t[j - 1], dt)
            u = np.interp(tw, t[i:j], vc[i:j])
            y = np.interp(tw, t[i:j], v[i:j])
            if np.all(np.isfinite(u)) and np.all(np.isfinite(y)) and np.std(u) > 0.05:
                mejor = None
                for T in np.arange(0.0, 0.82, 0.02):
                    k = int(round(T / dt))
                    us = np.r_[np.full(k, u[0]), u[:len(u) - k]]
                    for tau in (0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5, 0.6, 0.7, 0.8, 1.0, 1.2):
                        a = dt / (tau + dt)
                        uf, _ = lfilter([a], [1, a - 1], us, zi=[(1 - a) * y[0]])
                        den = float(np.dot(uf, uf))
                        if den <= 0:
                            continue
                        K = float(np.dot(uf, y) / den)
                        e = y - K * uf
                        r2 = 1 - np.var(e) / max(np.var(y), 1e-9)
                        if mejor is None or r2 > mejor[0]:
                            mejor = (r2, T, tau, K)
                if mejor and mejor[0] > 0.5:
                    res.append(mejor)
        i = j
    return res


def contacto(t, fase, vU, tz, vz_pad):
    ic = next((i for i, x in enumerate(fase) if x == "compromiso"), None)
    if ic is None:
        return None
    i = len(t)
    while i > ic and abs(vU[i - 1]) < 0.08:
        i -= 1
    it = i if i < len(t) - 3 else len(t) - 1
    j0 = max(0, it - 15)
    if it <= j0:
        return None
    jm = min(range(j0, it), key=lambda j: vU[j] if np.isfinite(vU[j]) else 9)
    vp = math.nan
    if tz is not None:              # pendiente de la Z cruda del pad en los 0.6 s antes del toque
        m = (tz >= t[jm] - 0.6) & (tz <= t[jm])
        if m.sum() >= 10 and np.ptp(tz[m]) >= 0.4:
            vp = float(np.polyfit(tz[m], vz_pad[m], 1)[0])
    return dict(i=it, jm=jm, vU=float(vU[jm]), vz_pad=vp, t_toque=float(t[it] - t[0]),
                retraso_decl=float(t[-1] - t[it]))


def analizar(f, info, sim=False):
    r = list(csv.DictReader(open(f, errors="replace")))
    k = re.search(r"aterrizaje_(\d{8}_\d{6})", f).group(1)
    ci = info.get(k, {})
    partes = os.path.abspath(f).split(os.sep)
    carpeta = next((x for x in partes if x.startswith(("vuelos_", "B4", "B5"))), partes[-2])
    if sim:
        carpeta = "/".join(partes[-3:-1])
    d = dict(carpeta=carpeta, log=k, filas=len(r),
             etiqueta=ci.get("etiqueta", ""), modo=ci.get("modo", ""), detector=ci.get("detector", ""),
             resultado=ci.get("resultado", ""), t=ci.get("t", math.nan), abortos=ci.get("abortos", -1),
             desarmo=ci.get("desarmo", 0))
    if not r:
        return d
    d["rt_ajuste23"] = int("rt_lim_vz" in r[0])
    d["rt_cols"] = int("rt_ok" in r[0])
    if len(r) < 100:
        return d
    t, pU, hc = col(r, "t"), col(r, "pU"), col(r, "h_cam")
    vU, vcU = col(r, "vU"), col(r, "vcU")
    roll, pitch = col(r, "roll"), col(r, "pitch")
    fase = [x["fase"] for x in r]
    ids = [x["id"] for x in r]
    exy = col(r, "e_xy")
    p = plataforma(t, pU, hc, roll, pitch)
    tz = vzp = None
    if p is not None:
        tg, zs, zg = p[:3]
        k5 = 5
        zc = np.where(np.diff(np.sign(zs)) != 0)[0]
        semi = [s for s in np.diff(tg[zc]) if s >= 0.6] if len(zc) > 1 else []
        vz = np.gradient(zs, 0.05)
        zb = banda(zg)
        pb = banda(np.interp(tg, t, pU) - np.polyval(np.polyfit(tg, np.interp(tg, t, pU), 1), tg))
        d.update(plat_dur=float(tg[-1] - tg[0]), plat_std_banda_cm=float(zb.std() * 100),
                 plat_p2p_cm=float(np.ptp(zs[k5:-k5]) * 100),
                 plat_semi_med=float(np.median(semi)) if semi else math.nan,
                 plat_f_eq=float(1 / (2 * np.median(semi))) if semi else math.nan,
                 plat_n_semi=len(semi), plat_vz_p95=float(np.percentile(np.abs(vz[k5:-k5]), 95)),
                 plat_corr_dron=float(np.corrcoef(zb, pb)[0, 1]))
        # escala camara / vz del EKF: pendiente de h_cam (banda) sobre la altura integrada (banda).
        # Sesgada si el pad se mueve correlacionado con el dron (el dron lo sigue): ver plat_corr_dron
        hb = banda(np.interp(tg, t[np.isfinite(hc)], hc[np.isfinite(hc)]))
        d["escala_cam_ekf"] = float(np.dot(hb, pb) / max(np.dot(pb, pb), 1e-9))
        tz, vzp = p[3], p[4]                       # Z cruda del pad (para la pendiente al tocar)
    c = contacto(t, fase, vU, tz, vzp)
    if c and d["resultado"].startswith("aterriz") or (c and sim):
        d.update(toque_vU=c["vU"], toque_vz_pad=c["vz_pad"],
                 toque_v_rel=c["vU"] - c["vz_pad"] if math.isfinite(c["vz_pad"]) else math.nan,
                 toque_exy_cm=float(exy[c["i"]] * 100), toque_retraso_decl=c["retraso_decl"])
        if sim and "gt_plat_vU" in r[0]:
            g = col(r, "gt_plat_vU")
            j = c["jm"]
            d["toque_v_rel_gt"] = float(vU[j] - g[j])
            d["toque_vz_pad_gt"] = float(g[j])
    # respuesta vertical
    rv = resp_vertical(t, vcU, vU, fase)
    if rv:
        a = np.array(rv)
        d.update(vert_n=len(rv), vert_T=float(np.median(a[:, 1])), vert_tau=float(np.median(a[:, 2])),
                 vert_K=float(np.median(a[:, 3])), vert_r2=float(np.median(a[:, 0])))
    # saltos de h_cam al cambiar de marcador
    nueva = [i for i in range(1, len(r)) if np.isfinite(hc[i]) and hc[i] != hc[i - 1]]
    sal = [abs(hc[b] - hc[a]) for a, b in zip(nueva, nueva[1:])
           if ids[a] != ids[b] and t[b] - t[a] < 0.1]
    cls = lambda s: "anillo" if s in ANILLO else s
    d.update(cambios_id=len(sal), salto_p90_cm=float(np.percentile(sal, 90) * 100) if sal else math.nan,
             frac_id1=sum(1 for i in nueva if ids[i] == "1") / max(len(nueva), 1),
             frac_id2=sum(1 for i in nueva if ids[i] == "2") / max(len(nueva), 1),
             frac_anillo=sum(1 for i in nueva if cls(ids[i]) == "anillo") / max(len(nueva), 1),
             det_hz=len(nueva) / max(t[-1] - t[0], 1e-3))
    return d


def version(f):
    """Codigo que volo, por lo que dejo en el log y la consola."""
    if not f.get("filas"):
        return "sin datos"
    if f.get("modo") == "fase" or not f.get("rt_cols"):
        return "B4 fase"
    if f.get("rt_ajuste23"):
        return "rt ajuste23" + (" +desarme" if f.get("desarmo") else "")
    return "rt 23nov"


def desenlace(f):
    """aterrizo / cancelado al activar / cancelado por el piloto / devuelto / Pi apagada / sin datos."""
    res = f.get("resultado", "")
    if not f.get("filas"):
        return "sin datos"
    if not res:
        return "Pi apagada"
    if res.startswith("cancel"):
        return "cancelado al activar" if (f.get("t") or 0) < 3.0 else "cancelado por el piloto"
    return res


def wilson(k, n, z=1.96):
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (c - h, c + h)


def exito(f, exy_max=0.10, v_max=0.6):
    """Criterio de CLAUDE.md con lo que hay en el vuelo: e_xy del script, |v_rel| = vU - vz del pad
    medida (si no hay medida, la vU), tiempo <= 90 s."""
    if desenlace(f) != "aterrizo":
        return False
    v = f.get("toque_v_rel", math.nan)
    if not math.isfinite(v):
        v = f.get("toque_vU", math.nan)
    e = f.get("toque_exy_cm", math.nan) / 100
    return math.isfinite(v) and abs(v) <= v_max and math.isfinite(e) and e <= exy_max and \
        (f.get("t") or 99) <= 90


def tabla_grupos(filas):
    grupos = {}
    for f in filas:
        grupos.setdefault(f["version"], []).append(f)
    print("| Version | Intentos | Aterrizo | Cancelado al activar | Cancelado por el piloto | Devuelto | "
          "Pi apagada | Exito / validos (IC95) | e_xy toque [cm] | v_rel toque [m/s] | vU toque [m/s] | "
          "abortos/intento | t [s] |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for g, fs in grupos.items():
        if g == "sin datos":
            continue
        c = {}
        for f in fs:
            c[desenlace(f)] = c.get(desenlace(f), 0) + 1
        val = [f for f in fs if desenlace(f) in ("aterrizo", "devuelto", "cancelado por el piloto")]
        k = sum(exito(f) for f in val)
        lo, hi = wilson(k, len(val))
        med = lambda key, e=1: (lambda v: f"{np.median(v)*e:.2f} ({np.min(v)*e:.2f} a {np.max(v)*e:.2f})"
                                if len(v) else "—")(
            np.array([f.get(key, math.nan) for f in fs if desenlace(f) == "aterrizo"
                      and math.isfinite(f.get(key, math.nan))]))
        ab = [f["abortos"] for f in fs if f.get("abortos", -1) >= 0 and desenlace(f) == "aterrizo"]
        print(f"| {g} | {len(fs)} | {c.get('aterrizo', 0)} | {c.get('cancelado al activar', 0)} | "
              f"{c.get('cancelado por el piloto', 0)} | {c.get('devuelto', 0)} | {c.get('Pi apagada', 0)} | "
              f"{k}/{len(val)} ({lo*100:.0f}-{hi*100:.0f} %) | {med('toque_exy_cm')} | {med('toque_v_rel')} | "
              f"{med('toque_vU')} | {np.mean(ab) if ab else math.nan:.1f} | {med('t')} |")


def resumen(filas, claves):
    out = []
    for k in claves:
        v = np.array([f.get(k, math.nan) for f in filas], float)
        v = v[np.isfinite(v)]
        if len(v):
            out.append(f"{k}: {np.median(v):.3g} ({np.percentile(v, 10):.3g}-{np.percentile(v, 90):.3g}, n={len(v)})")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tipo", choices=("vuelo", "sim"))
    ap.add_argument("carpetas", nargs="+")
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    filas, vistos = [], set()
    for c in a.carpetas:
        info = leer_consola(c)
        for f in sorted(glob.glob(os.path.join(c, "aterrizaje_*.csv"))):
            k = os.path.basename(f)
            if a.tipo == "vuelo" and k in vistos:     # la Pi copia logs de dias anteriores
                continue
            vistos.add(k)
            filas.append(analizar(f, info, sim=a.tipo == "sim"))
    for f in filas:
        f["version"] = version(f)
        f["desenlace"] = desenlace(f)
    claves = sorted({k for f in filas for k in f}, key=lambda k: (k not in (
        "carpeta", "log", "etiqueta", "modo", "detector", "resultado"), k))
    if a.csv:
        with open(a.csv, "w", newline="") as fo:
            w = csv.DictWriter(fo, fieldnames=claves)
            w.writeheader()
            for f in filas:
                w.writerow({k: (f"{v:.4g}" if isinstance(v, float) else v) for k, v in f.items()})
    if a.tipo == "vuelo":
        tabla_grupos(filas)
    for ln in resumen(filas, ["plat_std_banda_cm", "plat_f_eq", "plat_vz_p95", "plat_corr_dron",
                              "toque_vU", "toque_vz_pad", "toque_v_rel", "toque_v_rel_gt", "toque_exy_cm",
                              "vert_T", "vert_tau", "vert_K", "salto_p90_cm", "det_hz",
                              "escala_cam_ekf"]):
        print(ln)


if __name__ == "__main__":
    main()
