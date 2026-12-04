"""Flight attempts on the oscillating platform by parameter set, with the exclusion rules of the paper.
Usage: python3 -I flight_sets.py REPO_ROOT [--csv out.csv]
Sets are assigned by folder and by the label in the console (not by analizar_vuelos_reales.version()).
Each attempt is linked to its autopilot recorder session (grabador) by matching the roll angle of the
attempt log with the recorder ATTITUDE stream on the shared t_mono clock; battery voltage at activation
(SYS_STATUS) and autopilot messages during the attempt (STATUSTEXT) come from that session."""
import sys, os, glob, csv, math, hashlib, importlib.util, argparse
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("--csv")
A = ap.parse_args(); ROOT = A.root
spec = importlib.util.spec_from_file_location("avr", os.path.join(ROOT, "simulacion/tools/analizar_vuelos_reales.py"))
avr = importlib.util.module_from_spec(spec); spec.loader.exec_module(avr)

FOLDERS = [("vuelos_20261123_sesion120_132", None), ("vuelos_20261124_sesion133_136", None),
           ("vuelos_20261124_sesion137_147", None), ("vuelos_20261126_sesion148_168", "3"),
           ("vuelos_20261127_sesion169_174", "4")]

def read(path):
    try:
        return list(csv.DictReader(open(path, errors="replace")))
    except FileNotFoundError:
        return []

def session_data(folder):
    out = {}
    for s in sorted(glob.glob(os.path.join(ROOT, folder, "grabador", "sesion_*"))):
        att = read(os.path.join(s, "ATTITUDE.csv"))
        if not att:
            continue
        sy = read(os.path.join(s, "SYS_STATUS.csv"))
        st = read(os.path.join(s, "STATUSTEXT.csv"))
        out[os.path.basename(s)] = dict(
            ta=np.array([float(r["t_mono"]) for r in att]), roll=np.array([float(r["roll"]) for r in att]),
            tv=np.array([float(r["t_mono"]) for r in sy]), v=np.array([float(r["voltage_battery"]) / 1000 for r in sy]),
            msgs=[(float(r["t_mono"]), r["text"]) for r in st])
    return out

def link(t, roll, sess):
    best = (None, math.inf)
    m = np.isfinite(roll)
    for k, d in sess.items():
        if len(d["ta"]) < 10 or t[0] < d["ta"][0] or t[-1] > d["ta"][-1]:
            continue
        r = np.interp(t[m], d["ta"], d["roll"])
        e = float(np.sqrt(np.mean((r - roll[m]) ** 2)))
        if e < best[1]:
            best = (k, e)
    return best

rows, seen = [], set()
for folder, forced in FOLDERS:
    car = os.path.join(ROOT, folder, "dron_real")
    info = avr.leer_consola(car)
    sess = session_data(folder)
    for f in sorted(glob.glob(os.path.join(car, "aterrizaje_*.csv"))):
        h = hashlib.md5(open(f, "rb").read()).hexdigest()
        if h in seen:          # the Pi copies logs of earlier days into later folders
            continue
        seen.add(h)
        a = avr.analizar(f, info)
        a["folder"] = folder
        a["desenlace"] = avr.desenlace(a)
        if not a.get("filas"):
            a["set"] = "no data"; rows.append(a); continue
        lab = a.get("etiqueta", "")
        if a.get("modo") == "fase" or not a.get("rt_cols"):
            a["set"] = "phase"
        elif forced:
            a["set"] = forced
        else:
            a["set"] = "2" if a.get("rt_ajuste23") else "1"
        r = list(csv.DictReader(open(f, errors="replace")))
        t = np.array([avr.fl(x["t"]) for x in r]); roll = np.array([avr.fl(x["roll"]) for x in r])
        hc = np.array([avr.fl(x["h_cam"]) for x in r])
        a["n_det"] = int(sum(1 for i in range(1, len(r)) if np.isfinite(hc[i]) and hc[i] != hc[i - 1])
                         + (1 if len(r) and np.isfinite(hc[0]) else 0))
        k, e = link(t, roll, sess) if len(t) > 5 else (None, math.inf)
        a["session"], a["link_rms_deg"] = k, math.degrees(e) if math.isfinite(e) else math.nan
        if k:
            d = sess[k]
            mv = (d["tv"] >= t[0] - 2) & (d["tv"] <= t[0])
            a["v_act"] = float(np.median(d["v"][mv])) if mv.any() else math.nan
            a["ap_msgs"] = "; ".join(sorted({m for tm, m in d["msgs"] if t[0] <= tm <= t[-1] + 1}))
        else:
            a["v_act"], a["ap_msgs"] = math.nan, ""
        a["lab"] = lab
        rows.append(a)

def exclusion(a):
    d = a["desenlace"]
    if d == "Pi apagada":
        return "companion-computer power fault"
    if d == "cancelado al activar":
        return "cancelled at activation"
    if d == "devuelto" and (a.get("t") or 99) < 3.0:
        return "pad lost right after activation"
    if math.isfinite(a.get("v_act", math.nan)) and a["v_act"] < 9.5:
        return "battery below 9.5 V"
    if any(s in a.get("ap_msgs", "") for s in ("Thrust Loss", "Battery Failsafe", "Battery 1 is low")):
        return "thrust loss or battery failsafe"
    if d == "sin datos":
        return "no data"
    return ""

for a in rows:
    a["exclusion"] = exclusion(a) if a["set"] in ("1", "2", "3", "4") else "not a set"
    a["success"] = int(a["exclusion"] == "" and avr.exito(a))

for s in ("1", "2", "3", "4"):
    g = [a for a in rows if a["set"] == s]
    ex = {}
    for a in g:
        ex[a["exclusion"] or "valid"] = ex.get(a["exclusion"] or "valid", 0) + 1
    val = [a for a in g if a["exclusion"] == ""]
    k = sum(a["success"] for a in val)
    lo, hi = avr.wilson(k, len(val)) if val else (math.nan, math.nan)
    land = [a for a in val if a["desenlace"] == "aterrizo"]
    vrel = [abs(a["toque_v_rel"]) for a in land if math.isfinite(a.get("toque_v_rel", math.nan))]
    vu = [abs(a["toque_vU"]) for a in land if math.isfinite(a.get("toque_vU", math.nan))]
    vgate = [abs(a["toque_v_rel"]) if math.isfinite(a.get("toque_v_rel", math.nan)) else abs(a.get("toque_vU", math.nan)) for a in land]
    exy = [a.get("toque_exy_cm", math.nan) for a in land]
    print(f"SET {s}: attempts {len(g)}; {ex}")
    print(f"  outcomes of valid: { {o: sum(1 for a in val if a['desenlace']==o) for o in set(a['desenlace'] for a in val)} }")
    print(f"  success {k}/{len(val)} = {100*k/max(len(val),1):.0f}% ({100*lo:.0f}-{100*hi:.0f}%)")
    print(f"  landed {len(land)}; e_xy med {np.nanmedian(exy):.1f} cm, >10 cm: {sum(1 for x in exy if x > 10)} {sorted(round(x,1) for x in exy if x>10)}")
    print(f"  |v_rel| med {np.median(vrel) if vrel else math.nan:.2f} (n={len(vrel)}); |vU| med {np.median(vu) if vu else math.nan:.2f} (n={len(vu)}); >0.35: {sum(1 for x in vgate if x>0.35)}/{len(vgate)}; >0.6: {sum(1 for x in vgate if x>0.6)}")
    print(f"  time med {np.median([a['t'] for a in land]):.1f} s" if land else "")
tot = [a for a in rows if a["set"] in ("1", "2", "3") and a["exclusion"] == ""]
k = sum(a["success"] for a in tot); lo, hi = avr.wilson(k, len(tot))
print(f"TOTAL sets 1-3: {k}/{len(tot)} = {100*k/len(tot):.0f}% ({100*lo:.0f}-{100*hi:.0f}%)")
print("phase-sync attempts:", sum(1 for a in rows if a["set"] == "phase"))
if A.csv:
    keys = ["folder", "log", "set", "lab", "session", "link_rms_deg", "desenlace", "exclusion", "success", "t",
            "n_det", "v_act", "ap_msgs", "toque_exy_cm", "toque_v_rel", "toque_vU", "toque_vz_pad", "abortos",
            "plat_std_banda_cm", "plat_f_eq", "plat_vz_p95", "vert_T", "vert_tau", "vert_K"]
    with open(A.csv, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore"); w.writeheader(); w.writerows(rows)
