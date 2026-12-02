#!/usr/bin/env python3
"""
Grafica y diagnostica un log de aterrizaje_pd_ff.py.

Uso:
  python3 graficar_log.py                      # el log mas reciente de ~/dron_f450_sim/logs
  python3 graficar_log.py logs/aterrizaje_20261029_214500.csv

Genera <log>.png al lado del CSV e imprime un diagnostico:
  - amplitud y frecuencia dominante de la oscilacion (altura y X-Y),
  - ritmo real del lazo y huecos (s simulados),
  - antiguedad de la telemetria, saturacion de comandos,
  - error del estimador contra la verdad de Gazebo.
"""
import csv
import glob
import math
import os
import sys

import numpy as np


def cargar(ruta):
    filas = list(csv.DictReader(open(ruta)))
    if not filas:
        raise SystemExit("Log vacio")
    d = {}
    for k in filas[0]:
        if k == "fase":
            d[k] = np.array([f[k] for f in filas])
        else:
            d[k] = np.array([float(f[k]) if f[k] not in ("", "nan") else np.nan for f in filas])
    return d


def frec_dominante(t, x):
    m = np.isfinite(x)
    t, x = t[m], x[m]
    if len(t) < 50:
        return math.nan, math.nan
    tt = np.linspace(t[0], t[-1], len(t))
    xx = np.interp(tt, t, x - np.mean(x))
    X = np.abs(np.fft.rfft(xx * np.hanning(len(xx))))
    f = np.fft.rfftfreq(len(xx), tt[1] - tt[0])
    k = np.argmax(X[1:]) + 1
    return f[k], (np.percentile(x, 98) - np.percentile(x, 2)) / 2


def main():
    if len(sys.argv) > 1:
        ruta = sys.argv[1]
    else:
        raiz = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        logs = sorted(glob.glob(os.path.join(raiz, "logs", "aterrizaje_*.csv")))
        if not logs:
            raise SystemExit("No hay logs en " + os.path.join(raiz, "logs"))
        ruta = logs[-1]
    d = cargar(ruta)
    t = d["t"] - d["t"][0]
    print(f"Log: {ruta}  ({len(t)} filas, {t[-1]:.1f} s simulados)")

    # ---- diagnostico ----
    dt = np.diff(t)
    print(f"Lazo: dt mediano {np.median(dt) * 1000:.1f} ms (objetivo 20), "
          f"max {dt.max() * 1000:.0f} ms, huecos > 60 ms: {(dt > 0.06).sum()}")
    if "edad_tel" in d:
        e = d["edad_tel"][np.isfinite(d["edad_tel"])]
        if len(e):
            print(f"Telemetria: antiguedad mediana {np.median(e) * 1000:.0f} ms, "
                  f"p95 {np.percentile(e, 95) * 1000:.0f} ms (s simulados)")
    if "t_pc" in d and np.isfinite(d["t_pc"]).all():
        rtf = t[-1] / max(d["t_pc"][-1] - d["t_pc"][0], 1e-6)
        print(f"Factor de tiempo real durante el lazo: {rtf:.2f}")
    eh = d["h_est"] - d["h_ref"]
    m = np.isin(d["fase"], ["alinear", "descenso"])
    f_h, a_h = frec_dominante(t[m], eh[m])
    exy = np.hypot(d["pN"] - d["plat_N"], d["pE"] - d["plat_E"])
    f_x, a_x = frec_dominante(t[m], d["pN"][m] - d["plat_N"][m])
    f_y, a_y = frec_dominante(t[m], d["pE"][m] - d["plat_E"][m])
    print(f"Error de altura (h_est - h_ref): amplitud ~{a_h * 100:.1f} cm, frecuencia dominante {f_h:.2f} Hz")
    print(f"Error N: amplitud ~{a_x * 100:.1f} cm a {f_x:.2f} Hz;  error E: ~{a_y * 100:.1f} cm a {f_y:.2f} Hz")
    print(f"e_xy: mediana {np.nanmedian(exy) * 100:.1f} cm, max {np.nanmax(exy) * 100:.1f} cm")
    if "gt_exy" in d and np.isfinite(d["gt_exy"]).any():
        md = np.isin(d["fase"], ["descenso", "compromiso"])
        g = d["gt_exy"]
        print(f"e_xy real (Gazebo): mediana {np.nanmedian(g) * 100:.1f} cm, max {np.nanmax(g) * 100:.1f} cm; "
              f"RMS en descenso y compromiso {np.sqrt(np.nanmean(g[md] ** 2)) * 100:.1f} cm")
    if "gt_plat_x" in d and np.isfinite(d["gt_plat_x"]).any():
        _, iu = np.unique(d["t"], return_index=True)       # tiempos repetidos -> sin dividir por 0
        vx = np.gradient(d["gt_plat_x"][iu], d["t"][iu])
        vy = np.gradient(d["gt_plat_y"][iu], d["t"][iu])
        print(f"Plataforma en X-Y: recorrido x {np.nanmin(d['gt_plat_x']):+.2f}..{np.nanmax(d['gt_plat_x']):+.2f} m, "
              f"y {np.nanmin(d['gt_plat_y']):+.2f}..{np.nanmax(d['gt_plat_y']):+.2f} m, "
              f"velocidad max {np.nanmax(np.hypot(vx, vy)):.2f} m/s")
    sat = (np.abs(d["aU"]) >= 2.99).mean() * 100
    print(f"Comando vertical saturado el {sat:.0f} % del tiempo (a_cmd del PD)")
    if np.isfinite(d["gt_h"]).any():
        err = d["h_est"] - d["gt_h"]
        print(f"Estimador vs verdad de Gazebo: altura sesgo {np.nanmean(err) * 100:+.1f} cm, "
              f"desv. {np.nanstd(err) * 100:.1f} cm")
    print("Fases:", ", ".join(f"{f} {np.sum(d['fase'] == f) * 0.02:.1f}s"
                             for f in ["alinear", "descenso", "compromiso"] if np.any(d["fase"] == f)))

    # ---- grafica ----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(5, 1, figsize=(11, 14), sharex=True)
    colores = {"alinear": "#e8f0fe", "descenso": "#fef7e0", "compromiso": "#fce8e6"}
    for a in ax:
        ini = 0
        for i in range(1, len(t) + 1):
            if i == len(t) or d["fase"][i] != d["fase"][ini]:
                a.axvspan(t[ini], t[i - 1], color=colores.get(d["fase"][ini], "white"), lw=0)
                ini = i
        a.grid(alpha=0.3)
    ax[0].plot(t, d["pU"], label="patas del dron (EKF)")
    ax[0].plot(t, d["plat_U"], label="plataforma estimada")
    ax[0].plot(t, d["plat_U"] + d["h_ref"], "--", label="referencia")
    ax[0].set_ylabel("altura local [m]")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].plot(t, d["h_est"], label="h estimada")
    ax[1].plot(t, d["h_ref"], "--", label="h_ref")
    if np.isfinite(d["gt_h"]).any():
        ax[1].plot(t, d["gt_h"], ":", label="h real (Gazebo)")
    ax[1].set_ylabel("patas - superficie [m]")
    ax[1].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, (d["pN"] - d["plat_N"]) * 100, label="error N")
    ax[2].plot(t, (d["pE"] - d["plat_E"]) * 100, label="error E")
    if "gt_exy" in d and np.isfinite(d["gt_exy"]).any():
        ax[2].plot(t, d["gt_exy"] * 100, "k:", label="e_xy real (Gazebo)")
    ax[2].set_ylabel("error horizontal [cm]")
    ax[2].legend(loc="upper right", fontsize=8)
    ax[3].plot(t, d["aN"], label="a_cmd N")
    ax[3].plot(t, d["aE"], label="a_cmd E")
    ax[3].plot(t, d["aU"], label="a_cmd arriba")
    if "plat_aN" in d:
        ax[3].plot(t, d["plat_aN"], "--", lw=0.8, label="a plataforma N (est.)")
        ax[3].plot(t, d["plat_aE"], "--", lw=0.8, label="a plataforma E (est.)")
    if "vcU" in d:
        ax[3].plot(t, d["vcU"], ":", label="v_cmd arriba")
    ax[3].set_ylabel("comando")
    ax[3].legend(loc="upper right", fontsize=8)
    ax[4].plot(t, np.degrees(d["roll"]), label="roll")
    ax[4].plot(t, np.degrees(d["pitch"]), label="pitch")
    ax[4].set_ylabel("actitud [grados]")
    ax[4].set_xlabel("t simulado [s]  (azul: alinear, amarillo: descenso, rojo: compromiso)")
    ax[4].legend(loc="upper right", fontsize=8)
    fig.suptitle(os.path.basename(ruta))
    fig.tight_layout()
    png = os.path.splitext(ruta)[0] + ".png"
    fig.savefig(png, dpi=90)
    print(f"Grafica: {png}")


if __name__ == "__main__":
    main()
