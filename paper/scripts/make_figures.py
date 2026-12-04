"""Figures of F450_paper_v2 from the repository data (no new measurements).
Usage: python3 -I make_figures.py REPO_ROOT OUT_DIR
 - fig_ablation.pdf        : contact-window ablation, |v_rel| by arm and predicted vs. actual (arm A)
 - fig_flight_prediction.pdf: predicted vs. measured touchdown speed in flight, two parameter sets
Also prints the numbers quoted in the paper for these data."""
import sys, os, csv, math, glob, importlib.util
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)

def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m

INK, INK2, GRID = "#1a1a1a", "#555555", "#e3e3e3"
CA, CB, CC = "#2a78d6", "#e8742f", "#17a589"
plt.rcParams.update({"savefig.dpi": 300, "font.size": 8.5, "axes.titlesize": 9, "axes.labelsize": 8.5,
                     "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 7.5,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": INK2, "axes.grid": True, "grid.color": GRID,
                     "grid.linewidth": 0.6, "savefig.bbox": "tight", "pdf.fonttype": 3,
                     "legend.frameon": False, "lines.linewidth": 1.3, "axes.titleweight": "normal"})

# ---------------------------------------------------------------- Vicon
vic = os.path.join(ROOT, "vuelos_20261128_vicon")
sys.path.insert(0, os.path.join(vic, "scripts"))
comun = load("comun", os.path.join(vic, "scripts", "comun.py"))
gra = load("graficas", os.path.join(vic, "scripts", "graficas.py"))
avr = load("avr", os.path.join(ROOT, "simulacion/tools/analizar_vuelos_reales.py"))
files = comun.archivos(os.path.join(vic, "datos"))
V = [comun.cargar(f) for f in files]
R = [gra.analizar(v) for v in V]

def band_stats(v):
    """Same recipe as the onboard estimate (analizar_vuelos_reales.plataforma/banda) on the
    longest gap-free stretch of the Vicon platform height, resampled at 20 Hz."""
    tb, zb = v["raw"]["tb"], v["raw"]["Pb"][:, 2]
    ok = ~np.isnan(zb); tb, zb = tb[ok], zb[ok]
    cut = np.where(np.diff(tb) > 0.2)[0]
    segs = np.split(np.arange(len(tb)), cut + 1)
    s = max(segs, key=lambda i: tb[i[-1]] - tb[i[0]] if len(i) > 1 else 0)
    t, z = tb[s], zb[s]
    tg = np.arange(t[0], t[-1], 0.05)
    zg = np.interp(tg, t, z); zg = zg - np.polyval(np.polyfit(tg, zg, 1), tg)
    zs = np.convolve(zg, np.ones(5) / 5, "same")
    zc = np.where(np.diff(np.sign(zs)) != 0)[0]
    semi = [d for d in np.diff(tg[zc]) if d >= 0.6] if len(zc) > 1 else []
    return dict(dur=tg[-1] - tg[0], std_band_cm=float(avr.banda(zg).std() * 100),
                f_eq=float(1 / (2 * np.median(semi))) if semi else math.nan)

print("Vicon flights:")
for i, (v, r) in enumerate(zip(V, R)):
    b = band_stats(v)
    print(f" V{i+1}: e_contact {r['e_cont']*100:.1f} cm, amp(P5-P95)/2 {r['base_amp']*100:.1f} cm, "
          f"|vz| p95 {r['vz_p95']*100:.0f} cm/s, valid platform {v['valid_base']*100:.0f}%, "
          f"band std {b['std_band_cm']:.1f} cm over {b['dur']:.0f} s, f_eq {b['f_eq']:.2f} Hz")
allvz = np.concatenate([r["vz_ola"] for r in R])
allvz = allvz[np.abs(allvz) > 0.01]
print(f" pooled |vz| p95 (moving samples) {np.percentile(np.abs(allvz), 95):.3f} m/s")

# ---------------------------------------------------------------- ablation
rows = list(csv.DictReader(open(os.path.join(ROOT, "simulacion/resultados_offline/campana_B6_corridas.csv"))))
num = lambda x: float(x) if x not in ("", None) else math.nan
ARMS = [("A", "A: full\nwindow", CA), ("B", "B: no vehicle-\ndelay model", CB), ("C", "C: no speed\ngate", CC)]
fig, (a1, a2) = plt.subplots(1, 2, figsize=(6.8, 2.9), gridspec_kw=dict(width_ratios=[1.6, 1]))
por = {k: {x["seed"]: num(x["abs_v_rel_ms"]) for x in rows if x["arm"] == k} for k, _, _ in ARMS}
for s in sorted(por["A"]):
    a1.plot(range(3), [por[k].get(s, math.nan) for k, _, _ in ARMS], color=GRID, lw=0.7, zorder=1)
rng = np.random.default_rng(0)
for i, (k, name, c) in enumerate(ARMS):
    vals = np.array([x for x in por[k].values() if math.isfinite(x)])
    a1.scatter(i + rng.uniform(-0.06, 0.06, len(vals)), vals, s=14, color=c, edgecolor="white", lw=0.6, zorder=3)
    med = np.median(vals)
    a1.plot([i - 0.2, i + 0.2], [med, med], color=INK, lw=1.8, zorder=4)
    a1.text(i + 0.23, med, f"{med:.2f}\n{int((vals > 0.35).sum())}/{len(vals)} > 0.35", fontsize=6.8,
            color=INK2, va="center")
a1.axhline(0.35, color=INK2, ls=(0, (4, 3)), lw=0.9)
a1.set_xticks(range(3), [n for _, n, _ in ARMS], fontsize=7.2); a1.set_xlim(-0.4, 2.75); a1.set_ylim(0, 1.0)
a1.set_ylabel(r"$|v_\mathrm{rel}|$ at touchdown (m/s)"); a1.set_title("(a) Touchdown speed by arm", loc="left")
pa = np.array([[num(x["v_rel_predicted_ms"]), num(x["v_rel_ms"])] for x in rows if x["arm"] == "A"])
pa = pa[np.isfinite(pa).all(1)]
e = pa[:, 0] - pa[:, 1]
print(f"Arm A prediction: n {len(e)}, bias {e.mean():+.3f}, rms {np.sqrt((e**2).mean()):.3f}")
lim = [-0.5, 0]
a2.plot(lim, lim, color=INK2, ls=(0, (4, 3)), lw=0.9)
a2.scatter(pa[:, 0], pa[:, 1], s=14, color=CA, edgecolor="white", lw=0.6, zorder=3)
a2.set_xlim(lim); a2.set_ylim(lim)
a2.set_xlabel(r"predicted $v_\mathrm{rel}$ (m/s)"); a2.set_ylabel(r"actual $v_\mathrm{rel}$ (m/s)")
a2.set_title("(b) Prediction in arm A", loc="left")
a2.text(-0.48, -0.03, f"n = {len(e)}\nbias {e.mean():+.3f} m/s\nRMS {np.sqrt((e**2).mean()):.3f} m/s",
        fontsize=6.8, color=INK2, va="top")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_ablation.pdf")); plt.close(fig)

# ---------------------------------------------------------------- flight prediction
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pred_vs_real as pvr
fr = pvr.collect(ROOT)
fig, ax = plt.subplots(figsize=(3.4, 3.0))
lim = [0, 0.7]
ax.plot(lim, lim, color=INK2, ls=(0, (4, 3)), lw=0.9)
for name, sel, c, mk in (("set 1, initial model", ("1",), CB, "o"), ("sets 2-3, identified model", ("2", "3"), CA, "s")):
    g = [x for x in fr if x["set"] in sel and math.isfinite(x["prev"]) and math.isfinite(x["vU"])]
    n, b, rm = pvr.stat(g, "vU")          # b > 0: predicted speed lower than measured
    ax.scatter([-x["prev"] for x in g], [-x["vU"] for x in g], s=16, marker=mk, color=c, edgecolor="white",
               lw=0.6, zorder=3, label=f"{name} (n = {n}, {-b:+.2f} m/s)")
ax.set_xlim(lim); ax.set_ylim(lim)
ax.set_xlabel("predicted touchdown speed (m/s)"); ax.set_ylabel("measured descent speed at touchdown (m/s)")
ax.legend(loc="lower left", bbox_to_anchor=(0, 1.01), fontsize=6.5, handletextpad=0.2)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_flight_prediction.pdf")); plt.close(fig)
print("figures written to", OUT)

# ---------------------------------------------------------------- pad layout
import json, cv2
lay = json.load(open(os.path.join(ROOT, "dron_real_prueba/pi/real/pad_layout_20261119.json")))["esquinas_m"]
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
S, L = 2400, 0.175                       # canvas pixels, half-width in metres
canvas = np.full((S, S), 255, np.uint8)
to_px = lambda p: [(p[0] + L) / (2 * L) * S, (L - p[1]) / (2 * L) * S]
order = ["1"] + [k for k in lay if k not in ("1", "2")] + ["2"]   # ID 2 drawn last, inside ID 1
for k in order:
    n = 600
    img = cv2.aruco.generateImageMarker(dic, int(k), n)
    src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    dst = np.float32([to_px(c) for c in lay[k]])
    H = cv2.getPerspectiveTransform(src, dst)
    w = cv2.warpPerspective(img, H, (S, S), flags=cv2.INTER_NEAREST, borderValue=255)
    mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), H, (S, S), flags=cv2.INTER_NEAREST)
    canvas[mask > 0] = w[mask > 0]
fig, ax = plt.subplots(figsize=(3.3, 3.3))
ax.imshow(canvas, cmap="gray", extent=[-L * 1000, L * 1000, -L * 1000, L * 1000], interpolation="nearest",
          rasterized=True)
ax.set_xlim(-L * 1000, L * 1000); ax.set_ylim(-L * 1000, L * 1000)
ax.set_xticks([-150, -100, -50, 0, 50, 100, 150]); ax.set_yticks([-150, -100, -50, 0, 50, 100, 150])
ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.grid(False)
c2 = np.mean(lay["2"], axis=0) * 1000
ax.annotate("ID 2, 19.4 mm", xy=(c2[0], c2[1]), xytext=(48, 152), fontsize=7, color=CB,
            arrowprops=dict(arrowstyle="-", color=CB, lw=0.9), bbox=dict(fc="white", ec="none", pad=1))
ax.annotate("ID 1, 180 mm", xy=(60, -60), xytext=(25, -130), fontsize=7, color=CB,
            arrowprops=dict(arrowstyle="-", color=CB, lw=0.9), bbox=dict(fc="white", ec="none", pad=1))
c10 = np.mean(lay["10"], axis=0) * 1000
ax.annotate("ring, IDs 10–17, 30 mm", xy=(c10[0], c10[1] + 16), xytext=(-170, 152), fontsize=7, color=CB,
            arrowprops=dict(arrowstyle="-", color=CB, lw=0.9), bbox=dict(fc="white", ec="none", pad=1))
for k in lay:
    if k in ("1", "2"):
        continue
    c = np.mean(lay[k], axis=0) * 1000
    ax.text(c[0], c[1] - 24, k, ha="center", va="top", fontsize=6, color=INK2)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_pad_layout.pdf")); plt.close(fig)
print("pad layout: markers", sorted(lay, key=int))
