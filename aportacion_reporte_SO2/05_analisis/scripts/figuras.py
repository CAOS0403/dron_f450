#!/usr/bin/env python3
"""Figuras para el reporte (etiquetas en ingles). Uso: python3 figuras.py  -> ../../06_figuras/*.png"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from metricas_vuelos import intentos, load  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
DAT = os.path.join(AQUI, "..", "..", "04_datos", "vuelos_script")
OUT = os.path.join(AQUI, "..", "..", "06_figuras")
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 150})
COL = {"CENTRAR": "#d9d9d9", "BAJAR": "#c6dbef", "ESPERA-CENTRO": "#fdd0a2", "SEGUIR": "#c7e9c0",
       "FINAL": "#9ecae1", "TOQUE": "#fcbba1", "REENGANCHAR": "#dadaeb"}
EN = {"CENTRAR": "center", "BAJAR": "descend", "ESPERA-CENTRO": "wait (off-centre)", "SEGUIR": "track",
      "FINAL": "final", "TOQUE": "touchdown", "REENGANCHAR": "re-acquire"}


def tramo(fn, k):
    C = load(os.path.join(DAT, fn))
    ix = intentos(C)[k]
    a, b = ix[0], ix[-1]
    sel = (C["t"] >= C["t"][a] - 1) & (C["t"] <= C["t"][b] + 4)
    return C, sel, C["t"][a], C["t"][b]


def sombrear(ax, C, sel, t0):
    t, f = C["t"][sel] - t0, C["fase"][sel]
    i = 0
    vistos = set()
    while i < len(t):
        j = i
        while j + 1 < len(t) and f[j + 1] == f[i]:
            j += 1
        if f[i] in COL:
            ax.axvspan(t[i], t[j], color=COL[f[i]], alpha=0.6, lw=0, label=None if f[i] in vistos else EN[f[i]])
            vistos.add(f[i])
        i = j + 1


def guardar(fig, nombre):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, nombre))
    plt.close(fig)
    print("ok", nombre)


# 1) hover a 1 m
C = load(os.path.join(DAT, "V1_hover_1m_20261112.csv"))
ix = intentos(C)[0]
m = np.zeros(len(C["t"]), bool); m[ix[0]:ix[-1] + 1] = True; m &= ~np.isnan(C["e_fwd"])
fig, ax = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [1, 1.6]})
ax[0].plot(C["e_right"][m] * 100, C["e_fwd"][m] * 100, ".", ms=1.5, alpha=0.4, color="#2171b5")
for r in (5, 10, 15):
    ax[0].add_patch(plt.Circle((0, 0), r, fill=False, ls="--", color="k", lw=0.7))
    ax[0].text(r * 0.72, r * 0.72, f"{r} cm", fontsize=8)
ax[0].set_aspect("equal"); ax[0].set_xlim(-32, 32); ax[0].set_ylim(-32, 32)
ax[0].set_xlabel("pad offset, right (cm)"); ax[0].set_ylabel("pad offset, forward (cm)")
ax[0].set_title("Horizontal error, 72.6 s hover")
tt = C["t"][m] - C["t"][ix[0]]
ax[1].plot(tt, C["alt"][m], lw=0.8, label="camera height above pad")
ax[1].axhline(1.0, color="k", ls="--", lw=0.8, label="target 1.0 m")
ax2 = ax[1].twinx(); ax2.grid(False)
ax2.plot(tt, np.hypot(C["e_fwd"][m], C["e_right"][m]) * 100, lw=0.6, color="#e6550d", alpha=0.7, label="radial error")
ax2.set_ylabel("radial error (cm)", color="#e6550d")
ax[1].set_xlabel("time in GUIDED_NOGPS (s)"); ax[1].set_ylabel("height (m)"); ax[1].set_ylim(0.85, 1.15)
ax[1].legend(loc="upper left", fontsize=8); ax[1].set_title("Height hold and radial error (static pad)")
guardar(fig, "fig1_hover_1m.png")

# 2) primer aterrizaje automatico (v1, pad quieto) y 3) aterrizaje con anillo (v3)
for fn, nombre, titulo in (("V2_aterrizaje_v1_pad_quieto_20261112.csv", "fig2_aterrizaje_v1.png", "First autonomous landing (v1, static pad)"),
                           ("V4_aterrizaje_v3_anillo_20261113.csv", "fig3_aterrizaje_anillo_v3.png", "Landing with marker ring and state machine (v3)")):
    C, sel, ta, tb = tramo(fn, 0)
    t = C["t"][sel] - ta
    fig, ax = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    sombrear(ax[0], C, sel, ta)
    ax[0].plot(t, C["alt"][sel], color="#08519c", lw=1.2, label="camera height")
    if "alt_ref" in C:
        ax[0].plot(t, C["alt_ref"][sel], color="k", ls="--", lw=0.8, label="height reference")
    ax[0].axvline(tb - ta, color="r", lw=1, label="LAND requested")
    ax[0].set_ylabel("height above pad (m)"); ax[0].legend(fontsize=7, ncol=3, loc="upper right"); ax[0].set_title(titulo)
    sombrear(ax[1], C, sel, ta)
    ax[1].plot(t, np.hypot(C["e_fwd"][sel], C["e_right"][sel]) * 100, color="#e6550d", lw=1)
    ax[1].axvline(tb - ta, color="r", lw=1)
    if "n_marc" in C:
        a3 = ax[1].twinx(); a3.grid(False); a3.plot(t, C["n_marc"][sel], color="#31a354", lw=0.8); a3.set_ylabel("markers in view", color="#31a354")
    ax[1].set_ylabel("radial error (cm)"); ax[1].set_xlabel("time since script took control (s)")
    guardar(fig, nombre)

# 4) toque suave (v4)
C, sel, ta, tb = tramo("V6_aterrizaje_v4_toque_suave_b_20261113.csv", 0)
t = C["t"][sel] - ta
fig, ax = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
sombrear(ax[0], C, sel, ta)
ax[0].plot(t, C["alt"][sel], color="#08519c", lw=1.2, label="camera height")
ax[0].plot(t, C["alt_ref"][sel], color="k", ls="--", lw=0.8, label="height reference")
ax[0].axhline(0.057, color="gray", ls=":", lw=1, label="drone resting on pad (0.057 m)")
ax[0].axvline(tb - ta, color="r", lw=1, label="LAND requested")
ax[0].set_ylabel("height above pad (m)"); ax[0].legend(fontsize=7, ncol=2, loc="upper right")
ax[0].set_title("Landing with braking and touchdown phase (v4): commanded vs measured descent")
sombrear(ax[1], C, sel, ta)
th = C["thrust"][sel]
vcmd = np.where(th >= 0.5, (th - 0.5) * 2 * 2.5, (th - 0.5) * 2 * 1.5)
ax[1].plot(t, vcmd, color="k", lw=0.8, ls="--", label="commanded climb rate")
ax[1].plot(t, C["vz_up"][sel], color="#e6550d", lw=1, label="measured (camera)")
ax[1].axhline(-0.3, color="r", ls=":", lw=1, label="SO3 limit 0.3 m/s")
ax[1].set_ylabel("vertical speed (m/s)"); ax[1].set_xlabel("time since script took control (s)"); ax[1].legend(fontsize=7, ncol=3, loc="lower left")
ax[1].set_ylim(-0.8, 0.4)
guardar(fig, "fig4_toque_suave_v4.png")

# 5) velocidad de bajada al final por version
import csv  # noqa: E402
fil = [x for x in csv.DictReader(open(os.path.join(AQUI, "..", "salidas", "metricas_intentos.csv"))) if x["v_contacto_ms"] not in ("", "nan")]
etq = {"V2": "v1\nLAND at 0.12 m", "V4": "v3\nLAND at 0.15 m", "V5": "v4\nbrake + touchdown", "V6": "v4\nbrake + touchdown"}
fig, ax = plt.subplots(figsize=(7, 3.8))
xs, ys, yx, lab = [], [], [], []
for i, x in enumerate(fil):
    if x["archivo"].startswith("V2"):
        continue                      # en v1 el tramo de LAND (0.5 m/s) no lo vio la camara
    xs.append(i); ys.append(float(x["v_contacto_ms"])); yx.append(float(x["v_contacto_max_ms"]))
    lab.append(f"{etq[x['archivo'][:2]]}\n({x['archivo'][:2]} #{x['intento']})")
ax.bar(range(len(ys)), ys, color="#6baed6", label="median, last visible 6-15 cm")
ax.plot(range(len(ys)), yx, "v", color="#08519c", label="max")
ax.axhline(0.3, color="r", ls="--", lw=1, label="SO3 target <= 0.3 m/s")
ax.set_xticks(range(len(ys))); ax.set_xticklabels(lab, fontsize=7)
ax.set_ylabel("descent speed near contact (m/s)"); ax.legend(fontsize=7); ax.set_title("Descent speed just before touchdown (camera-measured)")
guardar(fig, "fig5_velocidad_contacto.png")
