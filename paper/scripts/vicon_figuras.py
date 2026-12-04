"""Secciones 4.1 y 9.5: vuelos con Vicon (M1-M5), Figura 2 (fig_platform_motion.pdf) y Figura 10 (fig_vicon_m3.png).

Usa la carga y el analisis de vuelos_20261128_vicon/scripts (comun.cargar y graficas.analizar).
Escribe las figuras en paper/figuras/ e imprime el error horizontal al contacto de cada vuelo.
"""
import glob
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RAIZ = Path(__file__).resolve().parents[2]
VD = RAIZ / "vuelos_20261128_vicon"
SALIDA = RAIZ / "paper" / "figuras"
sys.path.insert(0, str(VD / "scripts"))
import comun  # noqa: E402
import graficas  # noqa: E402

plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8,
                     "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.titlelocation": "left", "axes.grid": False,
                     "legend.frameon": False, "savefig.dpi": 400, "savefig.bbox": "tight"})

V = [comun.cargar(f) for f in sorted(glob.glob(str(VD / "datos" / "*.npz")))]
R = [graficas.analizar(v) for v in V]
for i, r in enumerate(R):
    e = r["e_cont"] * 100
    print(f"M{i + 1}: error horizontal al contacto {'---' if np.isnan(e) else f'{e:.1f} cm'}; "
          f"distancia al piso {r['d_piso'] * 100:.0f} cm")

# Figura 10: descenso y error horizontal de M3, con el tiempo medido desde el contacto.
v, r = V[2], R[2]
t = v["t"] - r["t_cont"]
D, B = v["dron"], v["base"]
m = (t >= -12) & (t <= 4)
fig, (a1, a2) = plt.subplots(2, 1, figsize=(3.5, 3.6), sharex=True)
a1.plot(t[m], D[m, 2], color="#2a78d6", lw=1.2, label="vehicle")
a1.plot(t[m], B[m, 2], color="#eb6834", lw=1.2, label="platform")
a1.set_ylabel("marker height (m)")
a1.legend(loc="lower left", ncol=2)
a1.set_title("Descent onto the moving platform")
a1.set_ylim(0.1, None)
a2.plot(t[m], r["e"][m] * 100, color="#0b0b0b", lw=1.2)
a2.set_ylabel("horizontal error (cm)")
a2.set_xlabel("time from contact (s)")
a2.set_ylim(bottom=0)
a2.set_title("Vehicle-to-platform horizontal distance")
for a in (a1, a2):
    a.axvline(0, color="#1baf7a", lw=1, ls=(0, (4, 3)))
    a.margins(x=0.02)
a2.annotate(f"contact: {r['e_cont'] * 100:.1f} cm", (0, r["e_cont"] * 100), xytext=(-60, 25),
            textcoords="offset points", fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6, color="#52514e"))
for a, letra in ((a1, "a"), (a2, "b")):
    a.text(-0.18, 1.02, letra, transform=a.transAxes, fontweight="bold", fontsize=10)
fig.align_ylabels()
fig.savefig(SALIDA / "fig_vicon_m3.png")
plt.close(fig)

# Figura 2: altura de la plataforma en M4 (ventana de 40 s con mas muestras en movimiento) y
# distribucion de su velocidad vertical en los cinco vuelos (sin las muestras con |v| <= 1 cm/s).
vel = np.concatenate([graficas.vel_base(x) for x in V])
mov_all = np.abs(vel)[np.abs(vel) > 0.01] * 100
p95 = np.percentile(mov_all, 95)
v4 = V[3]
tb, zb = v4["raw"]["tb"], v4["raw"]["Pb"][:, 2]
ok = ~np.isnan(zb)
tb, zb = tb[ok], zb[ok]
mov = np.abs(np.gradient(zb, tb)) > 0.01
inicios = np.arange(tb[0], tb[-1] - 40, 0.5)
s0 = inicios[int(np.argmax([np.sum(mov[(tb >= s) & (tb < s + 40)]) for s in inicios]))]
w = (tb >= s0) & (tb < s0 + 40)
print(f"Figura 2: ventana de M4 desde {s0:.1f} s; p95 de |v| de la plataforma {p95:.1f} cm/s (n = {len(mov_all)})")
fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 1.9), gridspec_kw=dict(width_ratios=[2.1, 1], wspace=0.3))
a1.plot(tb[w] - s0, (zb[w] - np.median(zb[w])) * 100, ".", ms=1.5, color="#eb6834")
a1.set_xlabel("time (s)")
a1.set_ylabel("platform height (cm)")
a1.set_title("Vertical motion of the platform, flight M4")
a2.hist(mov_all, bins=np.arange(0, 41, 1.5), color="#eb6834")
a2.axvline(p95, color="#333333", lw=1, ls=(0, (4, 3)))
a2.text(p95 + 0.8, a2.get_ylim()[1] * 0.9, f"p95 {p95:.0f} cm/s", fontsize=7)
a2.set_xlabel("|platform vertical speed| (cm/s)")
a2.set_ylabel("samples")
a2.set_title("Five motion-capture flights")
a1.text(-0.1, 1.02, "a", transform=a1.transAxes, fontweight="bold", fontsize=10)
a2.text(-0.25, 1.02, "b", transform=a2.transAxes, fontweight="bold", fontsize=10)
fig.savefig(SALIDA / "fig_platform_motion.pdf")
plt.close(fig)
