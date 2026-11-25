#!/usr/bin/env python3
"""Arma el paquete de resultados de la campana B5 (misma estructura que el de B4) y la comparacion
B4 / B5 / vuelo real. Solo lee logs.

Entradas: logs/B5/<condicion>/ (este arbol), ~/dron_f450_sim/logs/B4/zz_<f>/ (B4) y las carpetas de vuelo
          vuelos_2026112*/ del repositorio (tools/analizar_vuelos_reales.py).
Salidas : <out>/data/b5_runs.csv, b5_summary.csv, comparacion_b4_b5_vuelo.csv, stats.json,
          <out>/tabla_B5.tex, <out>/tabla_comparacion.tex, <out>/figures/*.png|pdf
Uso: /usr/bin/python3 tools/paquete_b5.py "/mnt/c/Users/Alberto Palacios/Documents/dron_paper_B5"
"""
import csv
import glob
import json
import math
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(RAIZ)                          # ~/dron_f450 (carpetas de vuelo)
B4 = os.path.expanduser("~/dron_f450_sim")
OUT = sys.argv[1]
sys.path.insert(0, os.path.join(RAIZ, "tools"))
import analizar_vuelos_reales as avr   # noqa: E402

C_BLUE, C_ORANGE, C_AQUA, C_VIOLET = "#2a78d6", "#eb6834", "#1baf7a", "#8a5cd6"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e6e5e1"

# (clave, descripcion, carpeta relativa a RAIZ, cuenta para B5)
COND = [
    ("zz_0.1", "Z sine 25 cm + zigzag, 0.1 Hz", "logs/B5/zz_0.1", True),
    ("zz_0.2", "Z sine 25 cm + zigzag, 0.2 Hz", "logs/B5/zz_0.2", True),
    ("zz_0.3", "Z sine 25 cm + zigzag, 0.3 Hz", "logs/B5/zz_0.3", True),
    ("azar15_zz", "as flown: random 0.2-0.5 Hz per cycle, 15 cm + zigzag", "logs/B5/azar15_zz", True),
    ("orig_0.126_zz", "original platform: 0.126 Hz, +-5 cm + zigzag", "logs/B5/orig_0.126_zz", True),
    ("azar15_zz_m1", "as flown, extra arm m1 (--rt-t-prev 0.5, experimental)", "logs/B5/azar15_zz_m1", False),
]
VUELOS = ["vuelos_20261123_sesion116_119/dron_real/logs_real", "vuelos_20261123_sesion120_132/dron_real",
          "vuelos_20261124_sesion133_136/dron_real", "vuelos_20261124_sesion137_147/dron_real"]


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def wilson(k, n, z=1.96):
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def textos(d):
    out = {}
    for f in glob.glob(os.path.join(d, "intento_*.txt")):
        txt = open(f, errors="ignore").read()
        m = re.search(r"Log: \S*/(aterrizaje_[0-9_]+\.csv)", txt)
        if m:
            out[m.group(1)] = (os.path.basename(f), txt)
    return out


def filas_campana(base, cond):
    runs = []
    for clave, desc, rel, cuenta in cond:
        d = os.path.join(base, rel)
        ruta = os.path.join(d, "resumen.csv")
        if not os.path.exists(ruta):
            continue
        tx = textos(d)
        for i, x in enumerate(csv.DictReader(open(ruta))):
            e, v, t, hz = (num(x.get(k)) for k in ("e_xy_real", "v_rel_real", "t_aterrizaje", "tasa_det"))
            res = x["resultado"]
            fallas = []
            if res != "aterrizo":
                fallas.append(res)
            else:
                if e is None or e > 0.10:
                    fallas.append("e_xy>10cm")
                if v is None or abs(v) > 0.6:
                    fallas.append("|v_rel|>0.6")
                if t is None or t > 90:
                    fallas.append("t>90s")
                if hz is None or hz < 20:
                    fallas.append("pose<20Hz")
            _, txt = tx.get(x.get("log", ""), ("", ""))
            sem = re.search(r"semilla-(\d+)", x.get("etiqueta", ""))
            runs.append(dict(
                condition=clave, description=desc, counts=cuenta, run=i + 1,
                seed=int(sem.group(1)) if sem else None, date=x.get("fecha"), result=res,
                success=not fallas, failure=";".join(fallas), handed_back=res == "devuelto",
                timeout=res == "tiempo", t_land_s=t, aborts=int(num(x.get("abortos")) or 0),
                aborts_lateral=len(re.findall(r"ABORTO \(e_xy", txt)),
                aborts_xy_window=len(re.findall(r"ABORTO \(sin ventana X-Y", txt)),
                aborts_in_commit=len(re.findall(r"ABORTO en el compromiso", txt)),
                aborts_height=len(re.findall(r"ABORTO \(error de altura", txt)),
                det_rate_hz=hz, e_xy_m=e, v_rel_ms=v, vz_platform_at_contact_ms=num(x.get("vz_plat_real")),
                window_wait_s=num(x.get("rt_t_ventana")), v_rel_predicted_ms=num(x.get("rt_v_rel_prev")),
                mode=x.get("modo_aterrizaje"), log=x.get("log", "")))
    return runs


def resumir(runs, claves):
    out = []
    for c in claves:
        rs = [r for r in runs if r["condition"] == c]
        n = len(rs)
        if not n:
            continue
        k = sum(r["success"] for r in rs)
        lo, hi = wilson(k, n)
        land = [r for r in rs if r["result"] == "aterrizo"]
        e = [r["e_xy_m"] * 100 for r in land if r["e_xy_m"] is not None]
        v = [abs(r["v_rel_ms"]) for r in land if r["v_rel_ms"] is not None]
        t = [r["t_land_s"] for r in land if r["t_land_s"] is not None]
        out.append(dict(
            condition=c, description=rs[0]["description"], counts=rs[0]["counts"], n=n, success=k,
            success_rate=k / n, wilson95_lo=lo, wilson95_hi=hi, landed=len(land),
            e_xy_median_cm=float(np.median(e)) if e else None, e_xy_p90_cm=float(np.percentile(e, 90)) if e else None,
            e_xy_max_cm=max(e) if e else None,
            v_rel_median_ms=float(np.median(v)) if v else None, v_rel_p90_ms=float(np.percentile(v, 90)) if v else None,
            v_rel_max_ms=max(v) if v else None, v_rel_over_035=sum(x > 0.35 for x in v),
            t_land_median_s=float(np.median(t)) if t else None, t_land_max_s=max(t) if t else None,
            aborts_total=sum(r["aborts"] for r in rs), aborts_per_run=sum(r["aborts"] for r in rs) / n,
            handed_back=sum(r["handed_back"] for r in rs), timeouts=sum(r["timeout"] for r in rs),
            e_xy_fail=sum("e_xy>10cm" in r["failure"] for r in rs),
            v_rel_fail=sum("|v_rel|>0.6" in r["failure"] for r in rs)))
    return out


def vuelo():
    """Intentos de vuelo con la receta de analizar_vuelos_reales.py (estimados: no hay verdad)."""
    filas, vistos = [], set()
    for c in VUELOS:
        d = os.path.join(REPO, c)
        info = avr.leer_consola(d)
        for f in sorted(glob.glob(os.path.join(d, "aterrizaje_*.csv"))):
            k = os.path.basename(f)
            if k in vistos:
                continue
            vistos.add(k)
            x = avr.analizar(f, info)
            x["version"] = avr.version(x)
            x["desenlace"] = avr.desenlace(x)
            filas.append(x)
    return filas


def comparar(runs_b4, runs_b5, filas_v):
    """Una fila por grupo: B4 principal, B5 por condicion y total, vuelo real por version del codigo."""
    out = []

    def fila_sim(nombre, rs):
        n = len(rs)
        k = sum(r["success"] for r in rs)
        lo, hi = wilson(k, n)
        land = [r for r in rs if r["result"] == "aterrizo"]
        e = [r["e_xy_m"] * 100 for r in land if r["e_xy_m"] is not None]
        v = [abs(r["v_rel_ms"]) for r in land if r["v_rel_ms"] is not None]
        return dict(group=nombre, source="Gazebo (ground truth)", n=n, success=k, wilson95_lo=lo, wilson95_hi=hi,
                    e_xy_median_cm=float(np.median(e)) if e else None, e_xy_max_cm=max(e) if e else None,
                    v_rel_median_ms=float(np.median(v)) if v else None, v_rel_max_ms=max(v) if v else None,
                    v_rel_over_035=sum(x > 0.35 for x in v), aborts_per_run=sum(r["aborts"] for r in rs) / max(n, 1),
                    handed_back=sum(r["handed_back"] for r in rs), timeouts=sum(r["timeout"] for r in rs),
                    other="")
    out.append(fila_sim("B4 main (Z 25 cm + zigzag, 0.1-0.3 Hz; phase sync, B4 realism)", runs_b4))
    for c in ("zz_0.1", "zz_0.2", "zz_0.3"):
        out.append(fila_sim(f"B5 {c}", [r for r in runs_b5 if r["condition"] == c]))
    out.append(fila_sim("B5 main (Z 25 cm + zigzag, 0.1-0.3 Hz)", [r for r in runs_b5 if r["condition"].startswith("zz_")]))
    for c in ("azar15_zz", "orig_0.126_zz", "azar15_zz_m1"):
        out.append(fila_sim(f"B5 {c}", [r for r in runs_b5 if r["condition"] == c]))
    for g in ("rt 23nov", "rt ajuste23", "B4 fase"):
        fs = [f for f in filas_v if f["version"].startswith(g) and f["desenlace"] in
              ("aterrizo", "devuelto", "cancelado por el piloto")]
        n = len(fs)
        k = sum(avr.exito(f) for f in fs)
        lo, hi = wilson(k, n)
        land = [f for f in fs if f["desenlace"] == "aterrizo"]
        e = [f["toque_exy_cm"] for f in land if math.isfinite(f.get("toque_exy_cm", math.nan))]
        v = [abs(f["toque_v_rel"]) if math.isfinite(f.get("toque_v_rel", math.nan)) else abs(f["toque_vU"])
             for f in land if math.isfinite(f.get("toque_vU", math.nan))]
        ab = [f["abortos"] for f in fs if f.get("abortos", -1) >= 0]
        excl = [f for f in filas_v if f["version"].startswith(g) and f["desenlace"] in
                ("cancelado al activar", "Pi apagada")]
        out.append(dict(group=f"Flight {g}", source="F450 (script estimate; v_rel = EKF vU - measured pad vz)",
                        n=n, success=k, wilson95_lo=lo, wilson95_hi=hi,
                        e_xy_median_cm=float(np.median(e)) if e else None, e_xy_max_cm=max(e) if e else None,
                        v_rel_median_ms=float(np.median(v)) if v else None, v_rel_max_ms=max(v) if v else None,
                        v_rel_over_035=sum(x > 0.35 for x in v), aborts_per_run=float(np.mean(ab)) if ab else None,
                        handed_back=sum(f["desenlace"] == "devuelto" for f in fs), timeouts=0,
                        other=f"excluded: {sum(f['desenlace'] == 'cancelado al activar' for f in excl)} cancelled at "
                              f"activation, {sum(f['desenlace'] == 'Pi apagada' for f in excl)} Pi power losses; "
                              f"{sum(f['desenlace'] == 'cancelado por el piloto' for f in fs)} cancelled by the pilot "
                              f"in flight (counted as failures)"))
    return out


def escribir_csv(ruta, filas):
    claves = list(filas[0])
    with open(ruta, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=claves)
        w.writeheader()
        for r in filas:
            w.writerow({k: ("" if v is None else (f"{v:.4f}" if isinstance(v, float) else v)) for k, v in r.items()})


def f_(v, d=1):
    return "--" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.{d}f}"


def tex_b5(summ, ruta):
    lines = [r"% B5 campaign, Gazebo + SITL, F450 model (generated by tools/paquete_b5.py; do not edit by hand)",
             r"\begin{table}[t]", r"\centering", r"\small",
             r"\caption{Autonomous landing of the F450 model (campaign B5: flown control code with the real-time "
             r"touchdown window and the ring pad; realism models recalibrated with the 23--24 Nov flights; platform "
             r"frequency unknown to the controller). Success: touchdown error $\le$ 10\,cm, $|v_\mathrm{rel}|\le$ "
             r"0.6\,m/s, $t\le$ 90\,s, pose $\ge$ 20\,Hz; 95\,\% Wilson intervals. Error, $|v_\mathrm{rel}|$ and time "
             r"over the runs that touched down.}", r"\label{tab:b5}",
             r"\begin{tabular}{@{}lrcrrrrrr@{}}", r"\toprule",
             r"Platform & Success & 95\,\% CI & \multicolumn{2}{c}{$e_{xy}$ [cm]} & "
             r"\multicolumn{2}{c}{$|v_\mathrm{rel}|$ [m/s]} & $t$ med. & Hand- \\",
             r" & $n/N$ & [\%] & med. & max & med. & max & [s] & backs \\", r"\midrule"]
    nombres = {"zz_0.1": "Sine 0.1 Hz + zigzag", "zz_0.2": "Sine 0.2 Hz + zigzag", "zz_0.3": "Sine 0.3 Hz + zigzag",
               "azar15_zz": "Random 0.2--0.5 Hz + zigzag", "orig_0.126_zz": "0.126 Hz, $\\pm$5 cm + zigzag",
               "azar15_zz_m1": "Random, arm m1 (exp.)"}
    for s in summ:
        lines.append(f"{nombres.get(s['condition'], s['condition'])} & {s['success']}/{s['n']} & "
                     f"{s['wilson95_lo'] * 100:.0f}--{s['wilson95_hi'] * 100:.0f} & {f_(s['e_xy_median_cm'])} & "
                     f"{f_(s['e_xy_max_cm'])} & {f_(s['v_rel_median_ms'], 2)} & {f_(s['v_rel_max_ms'], 2)} & "
                     f"{f_(s['t_land_median_s'])} & {s['handed_back']} \\\\")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    open(ruta, "w").write("\n".join(lines) + "\n")


PM = "$\\pm$"


def tex_comp(comp, ruta):
    lines = [r"% B4 vs B5 vs flight (generated by tools/paquete_b5.py; do not edit by hand)",
             r"\begin{table}[t]", r"\centering", r"\small",
             r"\caption{Simulation campaigns B4 and B5 against the F450 flights of 23--24 Nov. Gazebo values use the "
             r"ground truth; flight values are the script's estimates ($v_\mathrm{rel}$ = EKF vertical velocity minus the "
             r"measured pad velocity). 95\,\% Wilson intervals.}", r"\label{tab:b4b5flight}",
             r"\begin{tabular}{@{}lrcrrrrrr@{}}", r"\toprule",
             r"Group & Success & 95\,\% CI & $e_{xy}$ med. & $|v_\mathrm{rel}|$ med. & $|v_\mathrm{rel}|$ max & "
             r"Aborts/run & Hand-backs & Time-outs \\", r"\midrule"]
    for c in comp:
        grupo = c["group"].replace("_", " ").replace("+-", PM)
        lines.append(f"{grupo} & {c['success']}/{c['n']} & "
                     f"{f_(c['wilson95_lo'] * 100 if c['n'] else None, 0)}--{f_(c['wilson95_hi'] * 100 if c['n'] else None, 0)} & "
                     f"{f_(c['e_xy_median_cm'])} & {f_(c['v_rel_median_ms'], 2)} & {f_(c['v_rel_max_ms'], 2)} & "
                     f"{f_(c['aborts_per_run'])} & {c['handed_back']} & {c['timeouts']} \\\\")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    open(ruta, "w").write("\n".join(lines) + "\n")


def estilo(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
        ax.spines[s].set_linewidth(0.8)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def guardar(fig, nombre):
    os.makedirs(os.path.join(OUT, "figures"), exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(OUT, "figures", f"{nombre}.{ext}"), dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def fig_distribucion(runs_b4, runs_b5, filas_v, stats):
    grupos = [("B4\nsine", [r for r in runs_b4], C_ORANGE, "sim"),
              ("B5\nsine", [r for r in runs_b5 if r["condition"].startswith("zz_")], C_BLUE, "sim"),
              ("B5\nrandom", [r for r in runs_b5 if r["condition"] == "azar15_zz"], C_BLUE, "sim"),
              ("B5\n0.126 Hz", [r for r in runs_b5 if r["condition"] == "orig_0.126_zz"], C_BLUE, "sim"),
              ("B5 m1\nrandom", [r for r in runs_b5 if r["condition"] == "azar15_zz_m1"], C_AQUA, "sim"),
              ("flight\n23 Nov", [f for f in filas_v if f["version"].startswith("rt 23nov")], C_VIOLET, "vuelo"),
              ("flight\n24 Nov", [f for f in filas_v if f["version"].startswith("rt ajuste23")], C_VIOLET, "vuelo")]
    fig, axes = plt.subplots(1, 2, figsize=(7.6, 3.0))
    rng = np.random.default_rng(1)
    for ax, clave, thr, ylab in ((axes[0], "e", 10, "touchdown error $e_{xy}$ [cm]"),
                                 (axes[1], "v", 0.6, "$|v_\\mathrm{rel}|$ at touchdown [m/s]")):
        estilo(ax)
        for i, (lab, rs, col, tipo) in enumerate(grupos):
            if tipo == "sim":
                land = [r for r in rs if r["result"] == "aterrizo"]
                vals = [r["e_xy_m"] * 100 for r in land if r["e_xy_m"] is not None] if clave == "e" else \
                    [abs(r["v_rel_ms"]) for r in land if r["v_rel_ms"] is not None]
            else:
                land = [f for f in rs if f["desenlace"] == "aterrizo"]
                vals = [f["toque_exy_cm"] for f in land if math.isfinite(f.get("toque_exy_cm", math.nan))
                        and f["toque_exy_cm"] < 50] if clave == "e" else \
                    [abs(f["toque_v_rel"]) if math.isfinite(f.get("toque_v_rel", math.nan)) else abs(f["toque_vU"])
                     for f in land if math.isfinite(f.get("toque_vU", math.nan))]
            x = i + rng.uniform(-0.13, 0.13, len(vals))
            ax.scatter(x, vals, s=12, color=col, edgecolors="white", linewidths=0.5, zorder=3)
            if vals:
                ax.hlines(np.median(vals), i - 0.25, i + 0.25, color=INK, lw=1.2, zorder=4)
        ax.axhline(thr, color=INK2, lw=0.8, ls=(0, (4, 3)), zorder=2)
        if clave == "v":
            ax.axhline(0.35, color=GRID, lw=0.8, ls=(0, (1, 2)), zorder=2)
            ax.text(-0.5, 0.35, "team target", va="bottom", fontsize=6, color=INK2)
        ax.text(-0.5, thr, "criterion", va="bottom", fontsize=6, color=INK2)
        ax.set_xticks(range(len(grupos)))
        ax.set_xticklabels([g[0] for g in grupos], fontsize=6)
        ax.set_ylim(0, None)
        ax.set_ylabel(ylab, fontsize=8)
    fig.text(0.5, -0.06, "sine = 25 cm at 0.1-0.3 Hz + zigzag; random = 0.2-0.5 Hz per cycle, 15 cm + zigzag (as flown). "
             "Gazebo: ground truth. Flight: script estimate (one false 207 cm estimate after a late "
             "contact is not drawn).", ha="center", fontsize=6.5, color=INK2)
    fig.tight_layout()
    guardar(fig, "fig_distribution_b4_b5_flight")


def fig_altura(runs_b5, stats):
    ok = [r for r in runs_b5 if r["condition"] == "azar15_zz" and r["success"]]
    if not ok:
        return
    med = np.median([r["t_land_s"] for r in ok])
    r = min(ok, key=lambda x: abs(x["t_land_s"] - med))
    lg = list(csv.DictReader(open(os.path.join(RAIZ, "logs/B5/azar15_zz", r["log"]))))
    t0 = float(lg[0]["t"])
    t = np.array([float(x["t"]) - t0 for x in lg])
    plat = np.array([float(x["gt_plat_U"]) for x in lg])
    pies = plat + np.array([float(x["gt_h"]) for x in lg])
    fase = [x["fase"] for x in lg]
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    estilo(ax)
    sombra = {"alinear": "#f3f2ef", "descenso": "#ffffff", "compromiso": "#eef4fc"}
    nombres = {"alinear": "align", "descenso": "descent", "compromiso": "commit"}
    i = 0
    while i < len(fase):
        j = i
        while j + 1 < len(fase) and fase[j + 1] == fase[i]:
            j += 1
        ax.axvspan(t[i], t[j], color=sombra.get(fase[i], "white"), lw=0, zorder=0)
        if t[j] - t[i] > 1.0 or fase[i] == "compromiso":
            ax.text((t[i] + t[j]) / 2, 1.0, nombres.get(fase[i], fase[i]), transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=7, color=INK2)
        i = j + 1
    ax.plot(t, pies, color=C_BLUE, lw=1.6, label="drone (feet)")
    ax.plot(t, plat, color=C_ORANGE, lw=1.6, label="platform surface (random 0.2-0.5 Hz, 15 cm)")
    ax.set_xlabel("time since activation [s]", fontsize=8)
    ax.set_ylabel("height above ground [m]", fontsize=8)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2, fontsize=7, frameon=False)
    guardar(fig, "fig_height_as_flown")
    stats["fig_height"] = dict(log="logs/B5/azar15_zz/" + r["log"], run=r["run"], seed=r["seed"],
                               t_land_s=r["t_land_s"], e_xy_m=r["e_xy_m"], v_rel_ms=r["v_rel_ms"])


def pareado_m1(runs_b5):
    a = {r["seed"]: r for r in runs_b5 if r["condition"] == "azar15_zz"}
    b = {r["seed"]: r for r in runs_b5 if r["condition"] == "azar15_zz_m1"}
    ks = sorted(set(a) & set(b))
    d = dict(pairs=len(ks), success_base=sum(a[k]["success"] for k in ks), success_m1=sum(b[k]["success"] for k in ks),
             base_only=sum(a[k]["success"] and not b[k]["success"] for k in ks),
             m1_only=sum(b[k]["success"] and not a[k]["success"] for k in ks))
    n = d["base_only"] + d["m1_only"]
    kk = min(d["base_only"], d["m1_only"])
    d["mcnemar_p"] = min(1.0, 2 * sum(math.comb(n, i) for i in range(kk + 1)) / 2 ** n) if n else 1.0
    va = [abs(a[k]["v_rel_ms"]) for k in ks if a[k]["v_rel_ms"] is not None and b[k]["v_rel_ms"] is not None]
    vb = [abs(b[k]["v_rel_ms"]) for k in ks if a[k]["v_rel_ms"] is not None and b[k]["v_rel_ms"] is not None]
    d.update(v_rel_median_base=float(np.median(va)) if va else None, v_rel_median_m1=float(np.median(vb)) if vb else None,
             over_05_base=sum(x > 0.5 for x in va), over_05_m1=sum(x > 0.5 for x in vb),
             over_035_base=sum(x > 0.35 for x in va), over_035_m1=sum(x > 0.35 for x in vb))
    return d


def main():
    os.makedirs(os.path.join(OUT, "data"), exist_ok=True)
    runs_b5 = filas_campana(RAIZ, COND)
    runs_b4 = filas_campana(B4, [(f"zz_{f}", "B4 Z + zigzag", f"logs/B4/zz_{f}", True) for f in ("0.1", "0.2", "0.3")])
    summ = resumir(runs_b5, [c[0] for c in COND])
    filas_v = vuelo()
    comp = comparar(runs_b4, runs_b5, filas_v)
    escribir_csv(os.path.join(OUT, "data", "b5_runs.csv"), runs_b5)
    escribir_csv(os.path.join(OUT, "data", "b5_summary.csv"), summ)
    escribir_csv(os.path.join(OUT, "data", "comparacion_b4_b5_vuelo.csv"), comp)
    tex_b5(summ, os.path.join(OUT, "tabla_B5.tex"))
    tex_comp(comp, os.path.join(OUT, "tabla_comparacion.tex"))
    stats = {}
    principal = [r for r in runs_b5 if r["counts"] and r["condition"].startswith("zz_")]
    k, n = sum(r["success"] for r in principal), len(principal)
    stats["B5_main"] = dict(success=k, n=n, wilson=wilson(k, n))
    todos = [r for r in runs_b5 if r["counts"]]
    k, n = sum(r["success"] for r in todos), len(todos)
    stats["B5_all_counted"] = dict(success=k, n=n, wilson=wilson(k, n),
                                   aborts=dict(lateral=sum(r["aborts_lateral"] for r in todos),
                                               xy_window=sum(r["aborts_xy_window"] for r in todos),
                                               in_commit=sum(r["aborts_in_commit"] for r in todos),
                                               height=sum(r["aborts_height"] for r in todos)),
                                   dates=(min(r["date"] for r in todos), max(r["date"] for r in todos)) if todos else None)
    stats["m1_paired"] = pareado_m1(runs_b5)
    stats["fallas"] = [dict(condition=r["condition"], run=r["run"], seed=r["seed"], failure=r["failure"],
                            e_xy_m=r["e_xy_m"], v_rel_ms=r["v_rel_ms"], aborts=r["aborts"], log=r["log"])
                       for r in runs_b5 if not r["success"]]
    fig_distribucion(runs_b4, runs_b5, filas_v, stats)
    fig_altura(runs_b5, stats)
    json.dump(stats, open(os.path.join(OUT, "data", "stats.json"), "w"), indent=1, default=str)
    print(json.dumps({k: v for k, v in stats.items() if k != "fallas"}, indent=1, default=str))
    for c in comp:
        print(f"{c['group'][:60]:60s} {c['success']}/{c['n']}  e {f_(c['e_xy_median_cm'])}  v {f_(c['v_rel_median_ms'], 2)}"
              f"/{f_(c['v_rel_max_ms'], 2)}  ab {f_(c['aborts_per_run'])}  dev {c['handed_back']}  t {c['timeouts']}")


if __name__ == "__main__":
    main()
