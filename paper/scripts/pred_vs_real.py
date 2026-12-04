"""Predicted vs. measured touchdown speed in the flights on the oscillating platform.
Predicted: rt_v_rel_prev at the start of the last commit (contact-window prediction).
Measured: vehicle vertical speed at touchdown (vU, EKF) and, where the platform motion could be
reconstructed from the camera, the relative speed vU - vz_pad. Touchdown definition and version
labels from simulacion/tools/analizar_vuelos_reales.py.
Usage: python3 -I pred_vs_real.py REPO_ROOT"""
import sys, os, glob, csv, math, hashlib, importlib.util
import numpy as np

DIRS = ["vuelos_20261123_sesion120_132", "vuelos_20261124_sesion133_136", "vuelos_20261124_sesion137_147",
        "vuelos_20261126_sesion148_168"]
# parameter set by folder (version() of analizar_vuelos_reales labels set 3 as set 2)
SET_OF = {"vuelos_20261123_sesion120_132": "1", "vuelos_20261124_sesion133_136": "1",
          "vuelos_20261124_sesion137_147": "2", "vuelos_20261126_sesion148_168": "3"}


def collect(root):
    spec = importlib.util.spec_from_file_location("avr", os.path.join(root, "simulacion/tools/analizar_vuelos_reales.py"))
    avr = importlib.util.module_from_spec(spec); spec.loader.exec_module(avr)
    rows, seen = [], set()
    for d in DIRS:
        car = os.path.join(root, d, "dron_real")
        info = avr.leer_consola(car)
        for f in sorted(glob.glob(os.path.join(car, "aterrizaje_*.csv"))):
            h = hashlib.md5(open(f, "rb").read()).hexdigest()
            if h in seen:
                continue
            seen.add(h)
            a = avr.analizar(f, info)
            if not str(a.get("resultado", "")).startswith("aterriz"):
                continue
            r = list(csv.DictReader(open(f, errors="replace")))
            if not r or "rt_v_rel_prev" not in r[0]:
                continue
            fase = [x["fase"] for x in r]
            idx = [i for i, x in enumerate(fase) if x == "compromiso"]
            if not idx:
                continue
            i0 = idx[-1]
            while i0 > 0 and fase[i0 - 1] == "compromiso":
                i0 -= 1
            pv = math.nan
            for j in range(i0, -1, -1):
                pv = avr.fl(r[j].get("rt_v_rel_prev", ""))
                if math.isfinite(pv):
                    break
            if avr.version(a) == "B4 fase":
                continue
            rows.append(dict(log=a["log"], set=SET_OF[d], prev=pv,
                             vU=a.get("toque_vU", math.nan), vrel=a.get("toque_v_rel", math.nan)))
    return rows


def stat(rows, key):
    e = np.array([x[key] - x["prev"] for x in rows if math.isfinite(x["prev"]) and math.isfinite(x[key])])
    if not len(e):
        return 0, math.nan, math.nan
    # returned bias = predicted - measured velocity (velocities negative downwards, as in the user's convention):
    # negative = predicted touchdown slower than measured
    return len(e), float(-e.mean()), float(np.sqrt((e ** 2).mean()))


if __name__ == "__main__":
    rows = collect(sys.argv[1])
    for name, sel in (("set 1", ("1",)), ("set 2", ("2",)), ("set 3", ("3",)), ("sets 2-3", ("2", "3"))):
        g = [x for x in rows if x["set"] in sel]
        s = name
        n1, b1, r1 = stat(g, "vU")
        n2, b2, r2 = stat(g, "vrel")
        print(f"{s}: speed underestimate vs vehicle vz: n={n1} mean {b1:+.3f} m/s rms {r1:.3f}; "
              f"vs reconstructed v_rel: n={n2} mean {b2:+.3f} rms {r2:.3f}")
