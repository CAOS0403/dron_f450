#!/usr/bin/env python3
"""Metricas por intento de todos los registros del script de control (04_datos/vuelos_script/*.csv).

Un "intento" es un tramo continuo con sending=1 (el script tenia el mando en GUIDED_NOGPS).
Uso:  python3 metricas_vuelos.py ../../04_datos/vuelos_script/*.csv > ../salidas/metricas_vuelos.txt
Ademas escribe ../salidas/metricas_intentos.csv (una fila por intento).

Columnas de los CSV del script (t en s desde que arranco el script, reloj de la Pi):
  id        marcador usado (1, 2, o 99 = pose fusionada de todos los marcadores del pad)
  e_fwd, e_right  posicion del centro del pad respecto al dron, marco nivelado (m) = error horizontal
  alt       altura del lente sobre el pad (m), de la camara;  vz_up = su derivada filtrada (m/s, + = sube)
  roll_cmd, pitch_cmd  comandos a la Pixhawk (deg);  thrust  0.5 = mantener altura (GUID_OPTIONS=0:
            thrust es velocidad vertical: (thrust-0.5)*2*WP_SPD_UP(2.5) o *WP_SPD_DN(1.5) m/s)
  roll, pitch  actitud medida (deg);  mode, armed, sending;  bat_v
  (v2+) alt_ref, fase;  (v3+) vrel, aff_fwd, aff_right, n_marc
"""
import csv
import os
import sys

import numpy as np


def load(fn):
    r = list(csv.DictReader(open(fn)))

    def f(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return np.nan
    C = {k: np.array([f(x.get(k)) for x in r]) for k in r[0] if k not in ("mode", "fase")}
    C["mode"] = np.array([x["mode"] for x in r])
    C["fase"] = np.array([x.get("fase", "-") or "-" for x in r])
    return C


def intentos(C):
    idx = np.where(C["sending"] == 1)[0]
    return np.split(idx, np.where(np.diff(idx) > 5)[0] + 1) if len(idx) else []


def resumen(fn, C, ix, n):
    t = C["t"]
    a, b = ix[0], ix[-1]
    m = np.zeros(len(t), bool); m[a:b + 1] = True
    det = m & ~np.isnan(C["e_fwd"])
    rad = np.hypot(C["e_fwd"], C["e_right"])
    nxt = C["mode"][min(b + 3, len(t) - 1)]
    fases = C["fase"][m]
    seq = [fases[0]]
    for x in fases:
        if x != seq[-1]:
            seq.append(x)
    dt_med = (t[b] - t[a]) / max(len(ix) - 1, 1)
    dur_f = {k: round(float(np.sum(fases == k)) * dt_med, 1) for k in dict.fromkeys(fases)}
    resultado = {"LAND": "aterrizo (LAND)", "ALT_HOLD": "abortado/piloto a ALT_HOLD", "STABILIZE": "piloto a STABILIZE"}.get(nxt, nxt)
    # tramo final: desde el intento hasta 4 s despues (en LAND la camara a veces sigue viendo el pad)
    # velocidad de bajada en el ultimo tramo visible (lente a 6-15 cm del pad), solo si termino en LAND:
    # desde la ultima vez que el lente estuvo a mas de 20 cm, hasta 4 s despues del fin del intento.
    # Es una cota inferior de la velocidad de contacto: el ultimo par de cm suele quedar sin ver.
    alto = np.where(m & (C["alt"] > 0.20))[0]                # ultima vez que estuvo arriba de 20 cm:
    t0c = t[alto[-1]] if len(alto) else t[a]                 # desde ahi es la bajada final continua
    w = (t >= t0c) & (t <= t[b] + 4)
    baja = w & (C["alt"] < 0.15) & (C["alt"] > 0.06) & ~np.isnan(C["vz_up"])
    v_cont = float(-np.median(C["vz_up"][baja])) if baja.sum() >= 3 and nxt == "LAND" else np.nan
    v_cont_max = float(-np.min(C["vz_up"][baja])) if baja.sum() >= 3 and nxt == "LAND" else np.nan
    n_cont = int(baja.sum())
    land = (C["mode"] == "LAND") & (t > t[b]) & (t < t[b] + 10)
    t_desarme = np.nan
    if land.any():
        la = land & (C["armed"] == 1)
        if la.any():
            t_desarme = float(t[la][-1] - t[land][0])
    lv = np.where(det)[0]
    i_last = lv[-1] if len(lv) else a
    posado = land & (C["armed"] == 0) & ~np.isnan(C["e_fwd"])
    d = dict(
        archivo=os.path.basename(fn), intento=n, t_ini=round(float(t[a]), 1), duracion_s=round(float(t[b] - t[a]), 1),
        resultado=resultado, fases=" > ".join(seq), dur_fases=dur_f,
        alt_entrada=round(float(C["alt"][det][0]), 2) if det.any() else np.nan,
        err_entrada_cm=round(float(rad[det][0]) * 100, 1) if det.any() else np.nan,
        hz=round(len(ix) / max(t[b] - t[a], 1e-3), 1), deteccion_pct=round(100 * det.sum() / m.sum(), 1),
        err_med_cm=round(float(np.nanmedian(rad[det])) * 100, 1), err_p95_cm=round(float(np.nanpercentile(rad[det], 95)) * 100, 1),
        err_max_cm=round(float(np.nanmax(rad[det])) * 100, 1),
        dentro_5cm_pct=round(100 * float(np.mean(rad[det] < 0.05)), 1), dentro_10cm_pct=round(100 * float(np.mean(rad[det] < 0.10)), 1),
        cmd_max_deg=round(float(np.nanmax(np.abs(np.r_[C["roll_cmd"][m], C["pitch_cmd"][m]]))), 1),
        bat_v=round(float(np.nanmean(C["bat_v"][m])), 2),
        ultimo_visto_alt=round(float(C["alt"][i_last]), 3), ultimo_visto_err_cm=round(float(rad[i_last]) * 100, 1),
        v_contacto_ms=round(v_cont, 2) if not np.isnan(v_cont) else np.nan,
        v_contacto_max_ms=round(v_cont_max, 2) if not np.isnan(v_cont_max) else np.nan, n_cuadros_contacto=n_cont,
        land_a_desarme_s=round(t_desarme, 2) if not np.isnan(t_desarme) else np.nan,
        posado_err_cm=round(float(np.nanmedian(rad[posado])) * 100, 1) if posado.sum() > 20 else np.nan,
        marcadores_medio=round(float(np.nanmean(C["n_marc"][m])), 1) if "n_marc" in C else np.nan,
    )
    if fn.endswith("hover_1m_20261112.csv") or "V1_" in os.path.basename(fn):
        al = C["alt"][det]
        d.update(alt_media=round(float(np.mean(al)), 3), alt_sd_cm=round(float(np.std(al)) * 100, 1),
                 sesgo_fwd_cm=round(float(np.nanmean(C["e_fwd"][det])) * 100, 1),
                 sesgo_right_cm=round(float(np.nanmean(C["e_right"][det])) * 100, 1))
    return d


def main(files):
    filas = []
    for fn in files:
        C = load(fn)
        print(f"\n=== {os.path.basename(fn)}  ({len(C['t'])} filas, {C['t'][-1] - C['t'][0]:.0f} s)")
        for n, ix in enumerate(intentos(C), 1):
            if C["t"][ix[-1]] - C["t"][ix[0]] < 1.0:
                continue
            d = resumen(fn, C, ix, n)
            filas.append(d)
            for k, v in d.items():
                if k not in ("archivo",):
                    print(f"   {k:20s} {v}")
            print()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "salidas", "metricas_intentos.csv")
    keys = list(dict.fromkeys(k for d in filas for k in d))
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        for d in filas:
            w.writerow(d)


if __name__ == "__main__":
    main(sys.argv[1:])
