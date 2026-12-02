#!/usr/bin/env python3
"""Calibracion de --retardo-vz-extra para la campana B6 (1 dic 2026).

Respuesta vertical comando -> dron (vcU -> vU: retardo T, primer orden tau, ganancia K) con
resp_vertical() de tools/analizar_vuelos_reales.py, la misma receta en vuelo y en Gazebo. Por carpeta:
mediana por intento (vert_T / vert_tau / vert_K de analizar()) y su mediana entre intentos.

Regla fijada antes de medir (campana_B6_protocolo.md): S = el valor de la rejilla con T mediana mas
cercana a 0.30 s; empate -> el menor. Un retardo puro solo mueve T: tau y K se reportan, no se ajustan.

Uso:
  python3 -I tools/calibrar_vertical_b6.py --sim "S=0.00:logs/B6_calib/x0.00" "S=0.03:logs/B6_calib/x0.03" ... \
      --vuelo ../vuelos_20261123_sesion120_132/dron_real ... [--md salida.md]
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analizar_vuelos_reales as avr       # noqa: E402

T_OBJ = 0.30


def medir(carpetas, sim):
    filas = []
    for c in carpetas:
        info = avr.leer_consola(c)
        for f in sorted(os.listdir(c)):
            if f.startswith("aterrizaje_") and f.endswith(".csv"):
                d = avr.analizar(os.path.join(c, f), info, sim=sim)
                if not sim:
                    d["version"] = avr.version(d)
                filas.append(d)
    return filas


def resumen(filas):
    v = {k: np.array([f[k] for f in filas if math.isfinite(f.get(k, math.nan))], float)
         for k in ("vert_T", "vert_tau", "vert_K", "plat_p2p_cm", "plat_vz_p95")}
    out = dict(n=len(v["vert_T"]))
    for k, x in v.items():
        out[k] = (float(np.median(x)), float(np.percentile(x, 10)), float(np.percentile(x, 90))) if len(x) \
            else (math.nan,) * 3
    return out


def fmt(t, d=2):
    return "—" if not math.isfinite(t[0]) else f"{t[0]:.{d}f} ({t[1]:.{d}f}–{t[2]:.{d}f})"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", nargs="*", default=[], help="ETIQUETA:CARPETA (Gazebo)")
    ap.add_argument("--vuelo", nargs="*", default=[], help="carpetas de logs del vuelo (dron_real)")
    ap.add_argument("--md", default=None)
    a = ap.parse_args()
    lineas = ["| Fuente | Intentos con ajuste | T [s] | τ [s] | K | carrera del pad [cm] | |vz| p95 del pad [m/s] |",
              "|---|---|---|---|---|---|---|"]
    if a.vuelo:
        fv = [f for f in medir(a.vuelo, sim=False) if f.get("version", "").startswith("rt")]
        r = resumen(fv)
        lineas.append(f"| Vuelo (capa rt, 23–24 nov) | {r['n']} | {fmt(r['vert_T'])} | {fmt(r['vert_tau'])} | "
                      f"{fmt(r['vert_K'])} | {fmt(r['plat_p2p_cm'], 1)} | {fmt(r['plat_vz_p95'])} |")
    candidatos = []
    for e in a.sim:
        etq, c = e.split(":", 1)
        r = resumen(medir([c], sim=True))
        lineas.append(f"| Gazebo {etq} | {r['n']} | {fmt(r['vert_T'])} | {fmt(r['vert_tau'])} | "
                      f"{fmt(r['vert_K'])} | {fmt(r['plat_p2p_cm'], 1)} | {fmt(r['plat_vz_p95'])} |")
        if etq.startswith("S=") and math.isfinite(r["vert_T"][0]):
            candidatos.append((abs(r["vert_T"][0] - T_OBJ), float(etq[2:]), r["vert_T"][0]))
    if candidatos:
        _, s, t = min(candidatos)
        lineas.append("")
        lineas.append(f"Regla (T mediana más cercana a {T_OBJ:.2f} s, empate → el menor): "
                      f"**--retardo-vz-extra {s:g}** (T {t:.3f} s).")
    txt = "\n".join(lineas)
    print(txt)
    if a.md:
        open(a.md, "w").write(txt + "\n")


if __name__ == "__main__":
    main()
