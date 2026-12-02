#!/usr/bin/env python3
"""Paquete de resultados de la campana B6 (1 dic 2026). Solo lee logs; metricas y pruebas fijadas en
resultados_offline/campana_B6_protocolo.md ANTES de correr.

Entradas: logs/<raiz>/{A,B,C}/ (resumen.csv, intento_*.txt) de tools/campana_b6.sh.
Salidas : resultados_offline/campana_B6_corridas.csv, campana_B6_estadistica.json,
          campana_B6_vrel.png, campana_B6_prevista_vs_real.png (con --out se cambia la carpeta)
          y la tabla y las pruebas en markdown por la salida estandar.
Uso: /usr/bin/python3 tools/paquete_b6.py [--raiz B6] [--out resultados_offline] \
         [--paquete "/mnt/c/Users/Alberto Palacios/Documents/dron_paper_B6"]
     --paquete arma el paquete para el paper como dron_paper_B5: data/, figures/ (png y pdf), scripts/,
     tabla_B6.tex, tabla_pareada.tex y RESULTADOS_B6.md (de resultados_offline/).

Exito = aterrizo y e_xy <= 0.10 m, |v_rel| <= 0.6 m/s, t <= 90 s y pose >= 20 Hz (verdad de Gazebo,
como en B5). Pruebas pareadas por semilla:
  - Wilcoxon de rangos con signo (bilateral) en |v_rel| sobre las semillas con contacto en los dos brazos;
    efecto = Hodges-Lehmann de las diferencias (A - otro) con IC 95 % por inversion exacta de Wilcoxon,
    y r rank-biserial pareado.
  - McNemar exacto en exito (binomial en los discordantes); efecto = diferencia de proporciones pareada
    con IC 95 % de Newcombe (metodo 10).
  - Holm sobre las 4 pruebas como sensibilidad.
"""
import argparse
import csv
import glob
import json
import math
import os
import re

import numpy as np
from scipy import stats
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRAZOS = [("A", "A: full window"), ("B", "B: no drone-delay model"), ("C", "C: no velocity gate")]
# paleta de referencia (skill dataviz, slots 1-3, validados en palette.md); identidad tambien por posicion
COLOR = {"A": "#257de0", "B": "#f47230", "C": "#00b894"}
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e6e5e1"
V_GATE = 0.35
ABORTOS = {"lateral": r"ABORTO \(e_xy", "ventana_xy": r"ABORTO \(sin ventana X-Y",
           "compromiso": r"ABORTO en el compromiso", "altura": r"ABORTO \(error de altura"}


# --- de tools/paquete_b5.py (alli el modulo corre al importarse) ---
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


def binom2(k, n):                    # de tools/paquete_b5v2.py: binomial exacta bilateral, p = 1/2
    if n == 0:
        return 1.0
    k = min(k, n - k)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def textos(d):
    out = {}
    for f in glob.glob(os.path.join(d, "intento_*.txt")):
        txt = open(f, errors="ignore").read()
        m = re.search(r"Log: \S*/(aterrizaje_[0-9_]+\.csv)", txt)
        if m:
            out[m.group(1)] = (os.path.basename(f), txt)
    return out


# --- corridas ---
def leer(raiz):
    runs = []
    for b, _ in BRAZOS:
        d = os.path.join(RAIZ, "logs", raiz, b)
        ruta = os.path.join(d, "resumen.csv")
        if not os.path.exists(ruta):
            continue
        tx = textos(d)
        for x in csv.DictReader(open(ruta)):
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
            nombre, txt = tx.get(x.get("log", ""), ("", ""))
            sem = re.search(r"semilla-(\d+)", x.get("etiqueta", ""))
            r = dict(arm=b, seed=int(sem.group(1)) if sem else None, date=x.get("fecha"), result=res,
                     success=int(not fallas), failure=";".join(fallas), t_land_s=t,
                     aborts=int(num(x.get("abortos")) or 0),
                     e_xy_m=e if res == "aterrizo" else None,
                     v_rel_ms=v if res == "aterrizo" else None,
                     abs_v_rel_ms=abs(v) if (res == "aterrizo" and v is not None) else None,
                     vz_platform_ms=num(x.get("vz_plat_real")),
                     v_rel_predicted_ms=num(x.get("rt_v_rel_prev")),
                     window_wait_s=num(x.get("rt_t_ventana")), commits=int(num(x.get("rt_n_comp")) or 0),
                     det_rate_hz=hz, log=x.get("log", ""), attempt_file=nombre)
            for k, pat in ABORTOS.items():
                r[f"aborts_{k}"] = len(re.findall(pat, txt))
            runs.append(r)
    return runs


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else math.nan


def med(x):
    return float(np.median(x)) if len(x) else math.nan


def resumen_brazo(rs):
    n = len(rs)
    k = sum(r["success"] for r in rs)
    lo, hi = wilson(k, n)
    v = np.array([r["abs_v_rel_ms"] for r in rs if r["abs_v_rel_ms"] is not None])
    e = np.array([r["e_xy_m"] for r in rs if r["e_xy_m"] is not None])
    w = np.array([r["window_wait_s"] for r in rs if r["window_wait_s"] is not None])
    t = np.array([r["t_land_s"] for r in rs if r["t_land_s"] is not None and r["result"] == "aterrizo"])
    out = dict(n=n, success=k, wilson_lo=lo, wilson_hi=hi, touched=len(v),
               v_med=med(v), v_p90=pct(v, 90), v_frac_gt_035=float(np.mean(v > V_GATE)) if len(v) else math.nan,
               v_n_gt_035=int(np.sum(v > V_GATE)), exy_med_cm=med(e) * 100, exy_p90_cm=pct(e, 90) * 100,
               wait_med_s=med(w), wait_p90_s=pct(w, 90), t_med_s=med(t),
               aborts_mean=float(np.mean([r["aborts"] for r in rs])) if rs else math.nan,
               results={})
    for k_ in ABORTOS:
        out[f"aborts_{k_}"] = int(sum(r[f"aborts_{k_}"] for r in rs))
    for r in rs:
        out["results"][r["result"]] = out["results"].get(r["result"], 0) + 1
    fallas = {}
    for r in rs:
        for f in filter(None, r["failure"].split(";")):
            fallas[f] = fallas.get(f, 0) + 1
    out["failures"] = fallas
    return out


# --- pruebas ---
def _dist_signed_rank(n):
    """Distribucion exacta de T+ bajo H0 (conteos para T = 0..n(n+1)/2)."""
    c = np.zeros(n * (n + 1) // 2 + 1)
    c[0] = 1
    for i in range(1, n + 1):
        c[i:] = c[i:] + c[:-i].copy()
    return c / 2 ** n


def hodges_lehmann(d, conf=0.95):
    d = np.asarray(d, float)
    n = len(d)
    if n == 0:
        return math.nan, (math.nan, math.nan)
    w = np.sort([(d[i] + d[j]) / 2 for i in range(n) for j in range(i, n)])
    hl = float(np.median(w))
    cdf = np.cumsum(_dist_signed_rank(n))
    # k = mayor entero con P(T+ <= k - 1) <= alfa/2  ->  IC = [w_(k), w_(N+1-k)] (1-indexado)
    alfa = 1 - conf
    k = int(np.searchsorted(cdf, alfa / 2, side="right"))
    if k < 1:
        return hl, (math.nan, math.nan)
    return hl, (float(w[k - 1]), float(w[len(w) - k]))


def newcombe_pareado(a, b, c, d):
    """IC 95 % de p1 - p2 pareado (Newcombe 1998, metodo 10). a = ambos exito, b = solo 1, c = solo 2."""
    n = a + b + c + d
    if n == 0:
        return math.nan, (math.nan, math.nan)
    p1, p2 = (a + b) / n, (a + c) / n
    l1, u1 = wilson(a + b, n)
    l2, u2 = wilson(a + c, n)
    den = (a + b) * (c + d) * (a + c) * (b + d)
    phi = (a * d - b * c) / math.sqrt(den) if den > 0 else 0.0
    th = (b - c) / n
    dl = (p1 - l1) ** 2 - 2 * phi * (p1 - l1) * (u2 - p2) + (u2 - p2) ** 2
    du = (u1 - p1) ** 2 - 2 * phi * (u1 - p1) * (p2 - l2) + (p2 - l2) ** 2
    return th, (th - math.sqrt(max(dl, 0)), th + math.sqrt(max(du, 0)))


def comparar(runs, x, y):
    dx = {r["seed"]: r for r in runs if r["arm"] == x}
    dy = {r["seed"]: r for r in runs if r["arm"] == y}
    semillas = sorted(set(dx) & set(dy))
    # |v_rel|: semillas con contacto en los dos brazos
    par = [(dx[s]["abs_v_rel_ms"], dy[s]["abs_v_rel_ms"]) for s in semillas
           if dx[s]["abs_v_rel_ms"] is not None and dy[s]["abs_v_rel_ms"] is not None]
    out = dict(arms=f"{x} vs {y}", seeds=len(semillas), pairs_v=len(par))
    if len(par) >= 2:
        vx, vy = np.array(par).T
        d = vx - vy
        res = stats.wilcoxon(vx, vy, alternative="two-sided", zero_method="wilcox")
        nz = d[d != 0]
        rk = stats.rankdata(np.abs(nz))
        tp, tm = float(rk[nz > 0].sum()), float(rk[nz < 0].sum())
        hl, (lo, hi) = hodges_lehmann(d)
        out.update(wilcoxon_stat=float(res.statistic), wilcoxon_p=float(res.pvalue),
                   median_x=float(np.median(vx)), median_y=float(np.median(vy)),
                   median_diff=float(np.median(d)), hl_diff=hl, hl_ci=(lo, hi),
                   rank_biserial=(tp - tm) / (tp + tm) if tp + tm > 0 else 0.0,
                   n_x_lower=int(np.sum(d < 0)), n_y_lower=int(np.sum(d > 0)))
    # exito: McNemar exacto
    a = sum(1 for s in semillas if dx[s]["success"] and dy[s]["success"])
    b = sum(1 for s in semillas if dx[s]["success"] and not dy[s]["success"])
    c = sum(1 for s in semillas if not dx[s]["success"] and dy[s]["success"])
    d_ = sum(1 for s in semillas if not dx[s]["success"] and not dy[s]["success"])
    th, (lo, hi) = newcombe_pareado(a, b, c, d_)
    out.update(mcnemar_table=dict(both=a, only_x=b, only_y=c, neither=d_),
               mcnemar_p=binom2(b, b + c), diff_success=th, diff_success_ci=(lo, hi))
    return out


def holm(ps):
    orden = sorted(range(len(ps)), key=lambda i: ps[i])
    adj = [math.nan] * len(ps)
    m = len(ps)
    prev = 0.0
    for r, i in enumerate(orden):
        prev = max(prev, min(1.0, (m - r) * ps[i]))
        adj[i] = prev
    return adj


def prediccion(runs):
    e = [(r["v_rel_predicted_ms"], r["v_rel_ms"]) for r in runs
         if r["arm"] == "A" and r["v_rel_predicted_ms"] is not None and r["v_rel_ms"] is not None]
    if not e:
        return dict(n=0)
    p, v = np.array(e).T
    err = p - v
    return dict(n=len(e), bias=float(np.mean(err)), rms=float(np.sqrt(np.mean(err ** 2))),
                median_err=float(np.median(err)), corr=float(np.corrcoef(p, v)[0, 1]) if len(e) > 2 else math.nan,
                pairs=[(float(a), float(b)) for a, b in e])


# --- figuras ---
def estilo(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.yaxis.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def fig_vrel(runs, ruta):
    fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=200)
    estilo(ax)
    pos = {b: i for i, (b, _) in enumerate(BRAZOS)}
    por = {b: {r["seed"]: r["abs_v_rel_ms"] for r in runs if r["arm"] == b and r["abs_v_rel_ms"] is not None}
           for b, _ in BRAZOS}
    for s in sorted({s for d in por.values() for s in d}):          # lineas por semilla (pareo)
        xs = [pos[b] for b, _ in BRAZOS if s in por[b]]
        ys = [por[b][s] for b, _ in BRAZOS if s in por[b]]
        ax.plot(xs, ys, color=GRID, lw=0.8, zorder=1)
    rng = np.random.default_rng(0)
    for b, nombre in BRAZOS:
        v = np.array(list(por[b].values()))
        if not len(v):
            continue
        x = pos[b] + rng.uniform(-0.06, 0.06, len(v))
        ax.scatter(x, v, s=30, color=COLOR[b], edgecolor="white", linewidth=1.2, zorder=3)
        q1, m, q3 = np.percentile(v, [25, 50, 75])
        ax.plot([pos[b] - 0.22, pos[b] + 0.22], [m, m], color=INK, lw=2, zorder=4, solid_capstyle="round")
        ax.plot([pos[b] + 0.25] * 2, [q1, q3], color=INK2, lw=2, zorder=2, solid_capstyle="round")
        y_txt = m - 0.045 if abs(m - V_GATE) < 0.035 else m       # que no tape la linea de 0.35
        ax.annotate(f"median {m:.2f}\n{int(np.sum(v > V_GATE))}/{len(v)} > {V_GATE}", (pos[b] + 0.3, y_txt),
                    fontsize=8, color=INK2, va="center")
    ax.axhline(V_GATE, color=INK2, lw=1, ls=(0, (4, 3)), zorder=2)
    ax.text(-0.45, V_GATE + 0.008, f"{V_GATE} m/s (window gate)", fontsize=8, color=INK2)
    ax.set_xticks(range(len(BRAZOS)), [n for _, n in BRAZOS], color=INK)
    ax.set_xlim(-0.5, len(BRAZOS) - 0.1)
    ax.set_ylim(bottom=0)
    ax.set_ylabel("|v_rel| at touchdown [m/s] (Gazebo ground truth)", color=INK, fontsize=9)
    ax.set_title("B6: touchdown relative speed by arm (paired seeds joined)", color=INK, fontsize=10,
                 loc="left")
    fig.tight_layout()
    for r_ in (ruta if isinstance(ruta, (list, tuple)) else [ruta]):
        fig.savefig(r_)
    plt.close(fig)


def fig_prediccion(pred, ruta):
    fig, ax = plt.subplots(figsize=(4.6, 4.4), dpi=200)
    estilo(ax)
    ax.xaxis.grid(True, color=GRID, lw=0.8)
    if pred.get("n"):
        p, v = np.array(pred["pairs"]).T
        lim = [min(p.min(), v.min()) - 0.05, max(p.max(), v.max(), 0) + 0.05]
        ax.plot(lim, lim, color=INK2, lw=1, ls=(0, (4, 3)))
        ax.scatter(p, v, s=34, color=COLOR["A"], edgecolor="white", linewidth=1.2, zorder=3)
        ax.set_xlim(lim)
        ax.set_ylim(lim)
        ax.text(0.03, 0.97, f"n = {pred['n']}\nbias {pred['bias']:+.3f} m/s\nRMS {pred['rms']:.3f} m/s",
                transform=ax.transAxes, va="top", fontsize=8, color=INK2)
    ax.set_xlabel("predicted v_rel at last commit [m/s]", color=INK, fontsize=9)
    ax.set_ylabel("actual v_rel at touchdown [m/s]", color=INK, fontsize=9)
    ax.set_title("Arm A: predicted vs actual (line = identity)", color=INK, fontsize=10, loc="left")
    fig.tight_layout()
    for r_ in (ruta if isinstance(ruta, (list, tuple)) else [ruta]):
        fig.savefig(r_)
    plt.close(fig)


# --- salida ---
def f_(x, d=2):
    return "—" if x is None or (isinstance(x, float) and not math.isfinite(x)) else f"{x:.{d}f}"


# --- paquete para el paper (misma estructura que dron_paper_B5 / B5v2) ---
TEX_DESC = {"A": "A: full window", "B": "B: no drone-delay model", "C": "C: no velocity gate"}


def paquete(out, raiz, runs, summ, comps, pred):
    import shutil
    import subprocess
    for d in ("data", "figures", "scripts"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    claves = list(runs[0].keys())
    with open(os.path.join(out, "data", "b6_runs.csv"), "w", newline="") as fo:
        w = csv.DictWriter(fo, fieldnames=claves)
        w.writeheader()
        for r in sorted(runs, key=lambda r: (r["seed"] or 0, r["arm"])):
            w.writerow(r)
    cols = ["arm", "description", "n", "success", "success_rate", "wilson95_lo", "wilson95_hi", "landed",
            "v_rel_median_ms", "v_rel_p90_ms", "v_rel_over_035", "v_rel_frac_over_035", "e_xy_median_cm",
            "e_xy_p90_cm", "window_wait_median_s", "window_wait_p90_s", "t_land_median_s", "aborts_per_run",
            "aborts_lateral", "aborts_xy_window", "aborts_in_commit", "aborts_height", "failures"]
    with open(os.path.join(out, "data", "b6_summary.csv"), "w", newline="") as fo:
        w = csv.writer(fo)
        w.writerow(cols)
        for b, nombre in BRAZOS:
            s = summ[b]
            w.writerow([b, nombre, s["n"], s["success"], f"{s['success'] / s['n']:.4f}", f"{s['wilson_lo']:.4f}",
                        f"{s['wilson_hi']:.4f}", s["touched"], f"{s['v_med']:.4f}", f"{s['v_p90']:.4f}",
                        s["v_n_gt_035"], f"{s['v_frac_gt_035']:.4f}", f"{s['exy_med_cm']:.4f}",
                        f"{s['exy_p90_cm']:.4f}", f"{s['wait_med_s']:.4f}", f"{s['wait_p90_s']:.4f}",
                        f"{s['t_med_s']:.4f}", f"{s['aborts_mean']:.4f}", s["aborts_lateral"],
                        s["aborts_ventana_xy"], s["aborts_compromiso"], s["aborts_altura"],
                        ";".join(f"{k} {v}" for k, v in s["failures"].items())])
    pcols = ["comparison", "seeds", "pairs_v_rel", "v_rel_median_first", "v_rel_median_second", "hl_diff_ms",
             "hl_ci95_lo", "hl_ci95_hi", "rank_biserial", "first_lower", "second_lower", "wilcoxon_p",
             "wilcoxon_p_holm", "both_success", "only_first", "only_second", "neither", "diff_success",
             "diff_success_ci95_lo", "diff_success_ci95_hi", "mcnemar_p", "mcnemar_p_holm"]
    with open(os.path.join(out, "data", "pareado_b6.csv"), "w", newline="") as fo:
        w = csv.writer(fo)
        w.writerow(pcols)
        for c in comps:
            m = c["mcnemar_table"]
            w.writerow([c["arms"], c["seeds"], c["pairs_v"], f"{c['median_x']:.4f}", f"{c['median_y']:.4f}",
                        f"{c['hl_diff']:.4f}", f"{c['hl_ci'][0]:.4f}", f"{c['hl_ci'][1]:.4f}",
                        f"{c['rank_biserial']:.4f}", c["n_x_lower"], c["n_y_lower"], f"{c['wilcoxon_p']:.4f}",
                        f"{c['wilcoxon_p_holm']:.4f}", m["both"], m["only_x"], m["only_y"], m["neither"],
                        f"{c['diff_success']:.4f}", f"{c['diff_success_ci'][0]:.4f}",
                        f"{c['diff_success_ci'][1]:.4f}", f"{c['mcnemar_p']:.4f}", f"{c['mcnemar_p_holm']:.4f}"])
    commit = subprocess.run(["git", "-C", RAIZ, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    try:
        commit_campana = open(os.path.join(RAIZ, "logs", raiz, "commit.txt")).read().strip()
    except OSError:
        commit_campana = ""
    json.dump(dict(campaign_commit=commit_campana, package_commit=commit, summary=summ, comparisons=comps,
                   prediction={k: v for k, v in pred.items() if k != "pairs"}),
              open(os.path.join(out, "data", "stats.json"), "w"), indent=1, default=str)
    fig_vrel(runs, [os.path.join(out, "figures", "fig_b6_vrel." + e) for e in ("png", "pdf")])
    fig_prediccion(pred, [os.path.join(out, "figures", "fig_b6_predicted_vs_actual." + e) for e in ("png", "pdf")])
    # tablas
    L = [r"% B6 campaign: contact-window ablation, Gazebo + SITL, F450 model (generated by tools/paquete_b6.py; "
         r"do not edit by hand)", r"\begin{table}[t]", r"\centering", r"\small",
         r"\caption{Contact-window ablation (campaign B6): random 0.2--0.5\,Hz platform with 10\,cm stroke and "
         r"X-Y zigzag, flight-calibrated realism models, the same 20 realism seeds in every arm. Success: touchdown "
         r"error $\le$ 10\,cm, $|v_\mathrm{rel}|\le$ 0.6\,m/s, $t\le$ 90\,s, pose $\ge$ 20\,Hz; 95\,\% Wilson "
         r"intervals. Ground truth from Gazebo.}", r"\label{tab:b6}", r"\begin{tabular}{@{}lrcrrrrrr@{}}",
         r"\toprule",
         r"Arm & Success & 95\,\% CI & \multicolumn{2}{c}{$|v_\mathrm{rel}|$ [m/s]} & $>$0.35 & $e_{xy}$ med. & "
         r"Wait med. & $t$ med. \\",
         r" & $n/N$ & [\%] & med. & p90 & m/s & [cm] & [s] & [s] \\", r"\midrule"]
    for b, _ in BRAZOS:
        s = summ[b]
        L.append(f"{TEX_DESC[b]} & {s['success']}/{s['n']} & {s['wilson_lo'] * 100:.0f}--{s['wilson_hi'] * 100:.0f} & "
                 f"{s['v_med']:.2f} & {s['v_p90']:.2f} & {s['v_n_gt_035']}/{s['touched']} & {s['exy_med_cm']:.1f} & "
                 f"{s['wait_med_s']:.1f} & {s['t_med_s']:.1f} \\\\")
    L += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    open(os.path.join(out, "tabla_B6.tex"), "w").write("\n".join(L) + "\n")
    L = [r"% B6 paired comparisons (generated by tools/paquete_b6.py)", r"\begin{table}[t]", r"\centering",
         r"\small",
         r"\caption{Paired comparisons of campaign B6 (same realism seed). $|v_\mathrm{rel}|$: two-sided Wilcoxon "
         r"signed-rank test, Hodges--Lehmann estimate of the difference (full window minus ablation) with 95\,\% "
         r"CI. Success: exact McNemar test and paired difference with Newcombe 95\,\% CI. $p_\mathrm{Holm}$: Holm "
         r"correction over the four tests.}", r"\label{tab:b6pairs}", r"\begin{tabular}{@{}lrrcrrcr@{}}",
         r"\toprule",
         r"Comparison & Pairs & $\Delta|v_\mathrm{rel}|$ [m/s] & 95\,\% CI & $p$ & $p_\mathrm{Holm}$ & "
         r"$\Delta$ success [pp] (95\,\% CI) & $p_\mathrm{McN}$ \\", r"\midrule"]
    nom = {"A vs C": "A vs C (velocity gate)", "A vs B": "A vs B (delay model)"}
    for c in comps:
        L.append(f"{nom.get(c['arms'], c['arms'])} & {c['pairs_v']} & {c['hl_diff']:+.3f} & "
                 f"{c['hl_ci'][0]:+.3f} to {c['hl_ci'][1]:+.3f} & {c['wilcoxon_p']:.3f} & {c['wilcoxon_p_holm']:.3f} & "
                 f"{c['diff_success'] * 100:+.0f} ({c['diff_success_ci'][0] * 100:+.0f} to "
                 f"{c['diff_success_ci'][1] * 100:+.0f}) & {c['mcnemar_p']:.2f} \\\\")
    L += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    open(os.path.join(out, "tabla_pareada.tex"), "w").write("\n".join(L) + "\n")
    for f in ("tools/paquete_b6.py", "tools/campana_b6.sh", "tools/campana_gazebo.py", "tools/calibrar_b6.sh",
              "tools/calibrar_vertical_b6.py", "tools/analizar_vuelos_reales.py", "scripts/aterrizaje_sim_f450.py",
              "scripts/aterrizaje_tiempo_real.py", "scripts/realismo_b5.py"):
        shutil.copy2(os.path.join(RAIZ, f), os.path.join(out, "scripts", os.path.basename(f)))
    for f in ("campana_B6_protocolo.md", "campana_B6_calibracion.md"):
        shutil.copy2(os.path.join(RAIZ, "resultados_offline", f), os.path.join(out, "data", f))
    leeme = os.path.join(RAIZ, "resultados_offline", "RESULTADOS_B6.md")
    if os.path.exists(leeme):
        shutil.copy2(leeme, os.path.join(out, "RESULTADOS_B6.md"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raiz", default="B6")
    ap.add_argument("--out", default=os.path.join(RAIZ, "resultados_offline"))
    ap.add_argument("--prefijo", default="campana_B6")
    ap.add_argument("--paquete", default=None, help="carpeta del paquete para el paper (como dron_paper_B5)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = leer(a.raiz)
    if not runs:
        raise SystemExit(f"sin corridas en logs/{a.raiz}")
    claves = list(runs[0].keys())
    with open(os.path.join(a.out, f"{a.prefijo}_corridas.csv"), "w", newline="") as fo:
        w = csv.DictWriter(fo, fieldnames=claves)
        w.writeheader()
        for r in sorted(runs, key=lambda r: (r["seed"] or 0, r["arm"])):
            w.writerow(r)
    summ = {b: resumen_brazo([r for r in runs if r["arm"] == b]) for b, _ in BRAZOS}
    comps = [comparar(runs, "A", "C"), comparar(runs, "A", "B")]
    ps = [c.get("wilcoxon_p", math.nan) for c in comps] + [c["mcnemar_p"] for c in comps]
    adj = holm([p if math.isfinite(p) else 1.0 for p in ps])
    for i, c in enumerate(comps):
        c["wilcoxon_p_holm"], c["mcnemar_p_holm"] = adj[i], adj[i + 2]
    pred = prediccion(runs)
    json.dump(dict(summary=summ, comparisons=comps, prediction={k: v for k, v in pred.items() if k != "pairs"}),
              open(os.path.join(a.out, f"{a.prefijo}_estadistica.json"), "w"), indent=1, default=str)
    fig_vrel(runs, os.path.join(a.out, f"{a.prefijo}_vrel.png"))
    fig_prediccion(pred, os.path.join(a.out, f"{a.prefijo}_prevista_vs_real.png"))
    if a.paquete:
        paquete(a.paquete, a.raiz, runs, summ, comps, pred)

    print("| Brazo | n | Éxito (IC 95 % Wilson) | Tocó | \\|v_rel\\| mediana / p90 [m/s] | > 0.35 m/s | "
          "e_xy mediana / p90 [cm] | Espera en h_commit mediana / p90 [s] | Abortos/intento | "
          "t mediano [s] | Resultados | Fallas |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for b, nombre in BRAZOS:
        s = summ[b]
        print(f"| {nombre} | {s['n']} | {s['success']}/{s['n']} ({f_(s['wilson_lo'] * 100, 0)}–"
              f"{f_(s['wilson_hi'] * 100, 0)} %) | {s['touched']} | {f_(s['v_med'])} / {f_(s['v_p90'])} | "
              f"{s['v_n_gt_035']}/{s['touched']} ({f_(s['v_frac_gt_035'] * 100 if s['touched'] else math.nan, 0)} %) | "
              f"{f_(s['exy_med_cm'], 1)} / {f_(s['exy_p90_cm'], 1)} | {f_(s['wait_med_s'], 1)} / "
              f"{f_(s['wait_p90_s'], 1)} | {f_(s['aborts_mean'], 1)} (lat {s['aborts_lateral']}, xy "
              f"{s['aborts_ventana_xy']}, comp {s['aborts_compromiso']}, alt {s['aborts_altura']}) | "
              f"{f_(s['t_med_s'], 1)} | {', '.join(f'{k} {v}' for k, v in s['results'].items())} | "
              f"{', '.join(f'{k} {v}' for k, v in s['failures'].items()) or '—'} |")
    print()
    print("| Comparación | Pares \\|v_rel\\| | Mediana \\|v_rel\\| (1º / 2º) | HL de la diferencia (IC 95 %) | "
          "r rank-biserial | 1º menor / 2º menor | Wilcoxon p (Holm) | Éxito 2×2 (ambos / solo 1º / solo 2º / "
          "ninguno) | Δ éxito (IC 95 % Newcombe) | McNemar p (Holm) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for c in comps:
        m = c["mcnemar_table"]
        print(f"| {c['arms']} | {c['pairs_v']} | {f_(c.get('median_x'))} / {f_(c.get('median_y'))} | "
              f"{f_(c.get('hl_diff'), 3)} ({f_(c.get('hl_ci', (math.nan,) * 2)[0], 3)} a "
              f"{f_(c.get('hl_ci', (math.nan,) * 2)[1], 3)}) | {f_(c.get('rank_biserial'))} | "
              f"{c.get('n_x_lower', '—')} / {c.get('n_y_lower', '—')} | {f_(c.get('wilcoxon_p'), 3)} "
              f"({f_(c['wilcoxon_p_holm'], 3)}) | {m['both']} / {m['only_x']} / {m['only_y']} / {m['neither']} | "
              f"{f_(c['diff_success'] * 100, 0)} pp ({f_(c['diff_success_ci'][0] * 100, 0)} a "
              f"{f_(c['diff_success_ci'][1] * 100, 0)}) | {f_(c['mcnemar_p'], 3)} ({f_(c['mcnemar_p_holm'], 3)}) |")
    print()
    if pred.get("n"):
        print(f"Predicción en A (rt_v_rel_prev del último compromiso − v_rel real): n = {pred['n']}, sesgo "
              f"{pred['bias']:+.3f} m/s, RMS {pred['rms']:.3f} m/s, mediana {pred['median_err']:+.3f} m/s, "
              f"correlación {f_(pred['corr'])}.")


if __name__ == "__main__":
    main()
