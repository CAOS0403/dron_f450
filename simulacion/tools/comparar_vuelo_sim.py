#!/usr/bin/env python3
"""Compara un vuelo del F450 (logs de real/aterrizaje_real.py) con lo que predijo la simulacion.

Lee de una carpeta de logs (la logs_real/ copiada de la Pi):
  aterrizaje_<fecha>.csv  log del lazo a 50 Hz (mismo formato que en Gazebo; gt_* vacias)
  consola_<fecha>.txt     consola del lanzador (deteccion por imagen, edad de las imagenes,
                          latencia de la camara, resumen de cada intento)
  resumen.csv             una fila por intento (resultado, e_xy y v_rel estimados al tocar)
y calcula, con la misma receta para el vuelo y para la simulacion:
  1. respuesta de actitud comando -> actitud medida (retardo T, constante de tiempo tau,
     ganancia K; solo en los tramos en que el script mandaba) y el margen de fase del lazo
     horizontal con esa planta y las ganancias del vuelo;
  2. perturbacion horizontal: lo que el control tuvo que compensar, d = a_plataforma
     estimada + integral (N, E), con el pad a la vista: sesgo, desviacion y correlacion;
  3. deteccion del pad: detecciones / imagenes, huecos sin deteccion;
  4. latencias: edad de las imagenes al procesarlas, latencia de la camara, edad de la
     telemetria de altura;
  5. si hubo aterrizaje: e_xy y |v_rel| al tocar (ESTIMADOS por el script: en el dron no
     hay verdad de terreno; en la simulacion se da tambien el error del estimado).

La referencia de la simulacion (paquete_pi/analisis/referencia_simulacion.json) se genera
con la misma receta sobre los logs de la campana B4 de Gazebo:
  /usr/bin/python3 tools/comparar_vuelo_sim.py referencia logs/B4 logs/B4_diag_sin_perturbacion \
      --salida paquete_pi/analisis/referencia_simulacion.json

Uso con un vuelo:
  python3 tools/comparar_vuelo_sim.py vuelo logs_real_pi/2026-11-20 [--condicion zz] \
      [--freq-plataforma 0.2] [--salida informe.md] [--exportar-hover carpeta]
--condicion: z (plataforma solo en Z), zz (Z + zigzag) o sin (diagnostico sin perturbacion).
--freq-plataforma: la frecuencia programada en la plataforma, SOLO para comparar con el
periodo que midio el script (el control no la conoce).
--exportar-hover: escribe cada log con las columnas de los hover_*.csv de Carlos, para
alinear el vuelo con el grabador en tools/analizar_vuelo_f450.py --hover.
"""
import argparse
import csv
import datetime
import glob
import json
import math
import os
import re
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "tools"))
# en el repositorio: paquete_pi/analisis/; en el paquete de la PC: junto a tools/
REF_DEFECTO = next((r for r in (os.path.join(RAIZ, "referencia_simulacion.json"),
                                os.path.join(RAIZ, "paquete_pi", "analisis", "referencia_simulacion.json"))
                    if os.path.exists(r)),
                   os.path.join(RAIZ, "paquete_pi", "analisis", "referencia_simulacion.json"))
DT = 0.02
ACTIVAS = ("alinear", "descenso", "compromiso")
T_VISION = 0.04          # retardo de vision que se suma al de actitud para el margen de fase [s]

# Lo que supone la simulacion (CLAUDE.md, README 14, real/CAMBIOS_PARA_CARLOS.md)
MODELO = {
    "act_T": 0.13, "act_tau": 0.20, "act_K": 1.2,          # comando -> actitud (vuelos 11-12 nov)
    "pert_sesgo": 0.064, "pert_sd": 0.10, "pert_corr": 1.0,  # m/s^2 por eje, s
    "det_frac": 0.95, "det_rafaga_cuadros": 2.2,             # --perdida-f450
    "tel_p95": 0.17, "tel_max": 0.30,                        # --retraso-f450 (MAVProxy por UART)
    "wn_xy": 1.0, "zeta_xy": 0.9, "margen_fase": 32.5,
}
CRITERIOS = {"e_xy": 0.10, "e_xy_deseable": 0.05, "v_rel": 0.6, "t": 90.0, "pose_hz": 20.0}


# ------------------------------------------------------------------ lectura
def leer_log(ruta):
    with open(ruta, newline="") as f:
        filas = list(csv.DictReader(f))
    if len(filas) < 10:
        return None
    d = {}
    for k in filas[0]:
        if k == "fase":
            d[k] = np.array([r[k] for r in filas])
            continue
        v = []
        for r in filas:
            try:
                v.append(float(r[k]))
            except (TypeError, ValueError):
                v.append(math.nan)
        d[k] = np.array(v)
    return d


RE = {
    "det": re.compile(r"Detecciones del pad:\s+([\d.]+) Hz.*ID1 (\d+), ID2 (\d+), imagenes (\d+)"),
    "edad": re.compile(r"Edad de las imagenes al procesarlas: mediana (\d+) ms, p95 (\d+) ms"),
    "lat": re.compile(r"Latencia de la camara .*mediana (\d+) ms, p95 (\d+) ms"),
    "est": re.compile(r"Estimado al contacto: e_xy\s+([\d.]+) cm, v_rel ([+-][\d.]+) m/s"),
    "periodo": re.compile(r"periodo medido ([\d.]+) s"),
    "log": re.compile(r"Log: (\S+\.csv)"),
    "modo": re.compile(r"MODO: (VOLAR|OBSERVAR)"),
}


def leer_consolas(rutas):
    """-> ({log: datos del intento}, {latencias de camara}, modo global)."""
    por_log, lat, modo = {}, [], None
    for ruta in rutas:
        bloque = {}
        anillo = False
        for linea in open(ruta, errors="replace"):
            m = RE["modo"].search(linea)
            if m:
                modo = m.group(1)
            m = RE["lat"].search(linea)
            if m:
                lat.append((float(m.group(1)) / 1000, float(m.group(2)) / 1000))
            m = RE["periodo"].search(linea)
            if m:
                bloque.setdefault("periodos", []).append(float(m.group(1)))
            if linea.startswith("DETECTOR:") and "anillo" in linea:
                anillo = True
            m = RE["det"].search(linea)
            if m:
                hz, i1, i2, n = float(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))
                # con el detector con anillo la consola solo cuenta ID1 e ID2 (no los cuadros con
                # solo el anillo): la fraccion saldria baja en falso (36 % en los vuelos del 24 nov)
                frac = math.nan if anillo or not n else (i1 + i2) / n
                bloque.update(det_hz=hz, det_frac=frac, id1=i1, id2=i2)
            m = RE["edad"].search(linea)
            if m:
                bloque.update(edad_med=float(m.group(1)) / 1000, edad_p95=float(m.group(2)) / 1000)
            m = RE["est"].search(linea)
            if m:
                bloque.update(e_xy_est=float(m.group(1)) / 100, v_rel_est=float(m.group(2)))
            m = RE["log"].search(linea)
            if m:
                por_log[os.path.basename(m.group(1))] = bloque
                bloque = {}
    return por_log, lat, modo


def leer_resumen(carpeta):
    ruta = os.path.join(carpeta, "resumen.csv")
    if not os.path.exists(ruta):
        return []
    with open(ruta, newline="") as f:
        return list(csv.DictReader(f))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


# ------------------------------------------------------------------ metricas de un log
def malla(d):
    """Remuestrea a 50 Hz exactos (el lazo tiene jitter). -> (t, interp)"""
    t = d["t"]
    ok = np.isfinite(t)
    t = t[ok]
    g = np.arange(t[0], t[-1], DT)

    def f(col, nearest=False):
        y = d[col][ok]
        if nearest:
            idx = np.clip(np.searchsorted(t, g), 0, len(t) - 1)
            return y[idx]
        m = np.isfinite(y)
        if m.sum() < 2:
            return np.full(len(g), math.nan)
        return np.interp(g, t[m], y[m])
    return g, f, ok


def tiempos_deteccion(d):
    """Instantes con una deteccion nueva: cambia h_cam o el ID (el log guarda el ultimo)."""
    h, i, t = d["h_cam"], d["id"], d["t"]
    nueva = np.r_[True, (np.diff(h) != 0) | (np.diff(i) != 0)] & np.isfinite(h)
    return t[nueva]


def metricas_log(d, enviando):
    out = {}
    t = d["t"]
    out["dur"] = float(t[-1] - t[0])
    fases = d["fase"]
    activa = np.isin(fases, ACTIVAS)
    # --- deteccion: huecos entre detecciones nuevas
    td = tiempos_deteccion(d)
    if len(td) > 2:
        gaps = np.diff(td)
        out["hueco_max"] = float(gaps.max())
        out["huecos_025"] = int((gaps > 0.25).sum())
        out["frac_t_sin_det_01"] = float(gaps[gaps > 0.1].sum() / max(td[-1] - td[0], 1e-6))
    # --- latencia de la telemetria de altura
    et = d["edad_tel"][np.isfinite(d["edad_tel"])]
    if len(et):
        out["tel_med"], out["tel_p95"], out["tel_max"] = (float(np.median(et)),
                                                          float(np.percentile(et, 95)), float(et.max()))
    g, f, _ = malla(d)
    idx = np.clip(np.searchsorted(t, g), 0, len(t) - 1)
    act_g = activa[idx]
    # pad a la vista: deteccion nueva hace <= 0.15 s
    j = np.searchsorted(td, g, side="right") - 1
    visto = (j >= 0) & (g - td[np.clip(j, 0, None)] <= 0.15)
    # --- perturbacion horizontal compensada: a_plataforma estimada + integral
    dN = f("plat_aN") + np.nan_to_num(f("int_x"))
    dE = f("plat_aE") + np.nan_to_num(f("int_y"))
    m = act_g & visto & np.isfinite(dN) & np.isfinite(dE)
    if m.sum() > 5 / DT:
        out["pert_n_s"] = float(m.sum() * DT)
        out["pert_sesgo"] = float(math.hypot(dN[m].mean(), dE[m].mean()) / math.sqrt(2))
        out["pert_sd"] = float(math.sqrt((dN[m].var() + dE[m].var()) / 2))
        out["pert_corr"] = corr_tiempo(dN, dE, m)
    # --- error horizontal en la alineacion (vaiven del hover)
    ex = d["e_xy"][(fases == "alinear") & np.isfinite(d["e_xy"])]
    if len(ex) > 50:
        out["exy_alinear_med"] = float(np.median(ex))
    # --- respuesta de actitud (solo si el script mandaba)
    if enviando:
        res = []
        for ax in ("roll", "pitch"):
            u = f(ax + "_c")
            y = np.degrees(f(ax))
            mk = act_g & np.isfinite(u) & np.isfinite(y)
            if mk.sum() > 3 / DT and np.std(u[mk]) > 0.2:
                r = ajustar_actitud(u, y, mk)
                if r:
                    out[f"act_{ax}"] = r
                    if r["r2"] > 0.5 and 0.4 < r["K"] < 2.5:
                        res.append(r)
        if res:
            out["act_T"] = float(np.median([r["T"] for r in res]))
            out["act_tau"] = float(np.median([r["tau"] for r in res]))
            out["act_K"] = float(np.median([r["K"] for r in res]))
    return out


def ajustar_actitud(u, y, mk, max_s=60.0):
    """fopdt de analizar_vuelo_f450 en dos pasos (malla gruesa y fina alrededor del mejor),
    con hasta max_s segundos de datos repartidos en el vuelo: ~10 veces mas rapido."""
    from analizar_vuelo_f450 import fopdt
    idx = np.where(mk)[0]
    if len(idx) * DT > max_s:
        bloques = np.array_split(idx, 20)
        largo = int(max_s / DT / 20)
        m2 = np.zeros_like(mk)
        for b in bloques:
            m2[b[:largo]] = True
        mk = m2 & mk
    r = fopdt(u, y, mk, DT, np.arange(0.0, 0.42, 0.03), np.arange(0.03, 0.62, 0.04))
    if not r:
        return None
    return fopdt(u, y, mk, DT, np.arange(max(r["T"] - 0.03, 0.0), r["T"] + 0.031, 0.01),
                 np.arange(max(r["tau"] - 0.04, 0.02), r["tau"] + 0.041, 0.01)) or r


def corr_tiempo(x, y, m):
    """Tiempo [s] en que la autocorrelacion de la perturbacion baja a 1/e (tramos validos)."""
    acs = []
    for z in (x, y):
        z = np.where(m, z - z[m].mean(), 0.0)
        w = m.astype(float)
        n = len(z)
        lags = range(1, min(int(5 / DT), n // 2))
        c0 = (z * z).sum() / max(w.sum(), 1)
        if c0 <= 0:
            return math.nan
        ac = [((z[:-k] * z[k:]).sum() / max((w[:-k] * w[k:]).sum(), 1)) / c0 for k in lags]
        acs.append(ac)
    ac = np.mean(acs, axis=0)
    i = np.where(ac < math.exp(-1))[0]
    return float((i[0] + 1) * DT) if len(i) else math.nan


# ------------------------------------------------------------------ carpeta -> metricas
def analizar_carpeta(carpetas, exportar=None):
    """Lista de intentos (uno por log o fila de resumen) con sus metricas."""
    intentos, lat_cam = [], []
    for carpeta in carpetas:
        consolas = sorted(glob.glob(os.path.join(carpeta, "consola_*.txt")) +
                          glob.glob(os.path.join(carpeta, "intento_*.txt")))
        por_log, lat, modo = leer_consolas(consolas)
        lat_cam += lat
        resumen = {r.get("log", ""): r for r in leer_resumen(carpeta)}
        for r in leer_resumen(carpeta):
            if not r.get("log"):          # intentos que no llegaron al lazo (sin_pad, cancelado)
                intentos.append(dict(carpeta=carpeta, log="", resultado=r.get("resultado", "")))
        for ruta in sorted(glob.glob(os.path.join(carpeta, "aterrizaje_*.csv"))):
            nombre = os.path.basename(ruta)
            d = leer_log(ruta)
            if d is None:
                continue
            fila = resumen.get(nombre, {})
            observar = "OBSERVAR" in fila.get("modo", "") or (not fila and modo == "OBSERVAR")
            x = dict(carpeta=carpeta, log=nombre, resultado=fila.get("resultado", ""),
                     enviando=not observar, t_aterrizaje=num(fila.get("t_aterrizaje")),
                     e_xy_est=num(fila.get("e_xy_est")), v_rel_est=num(fila.get("v_rel_est")),
                     e_xy_real=num(fila.get("e_xy_real")), v_rel_real=num(fila.get("v_rel_real")),
                     tasa_det_hz=num(fila.get("tasa_det")), etiqueta=fila.get("etiqueta", ""))
            x.update(por_log.get(nombre, {}))
            x.update(metricas_log(d, not observar))
            intentos.append(x)
            if exportar:
                exportar_hover(d, not observar, os.path.join(exportar, "hover_" + nombre))
    return intentos, lat_cam


def exportar_hover(d, enviando, ruta):
    """Columnas de los hover_*.csv de Carlos (t, roll, pitch, roll_cmd, pitch_cmd, sending,
    armed, id) para tools/analizar_vuelo_f450.py --hover. t es time.monotonic() de la Pi."""
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    td = set(np.round(tiempos_deteccion(d), 4))
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "roll", "pitch", "roll_cmd", "pitch_cmd", "sending", "armed", "id"])
        for k in range(len(d["t"])):
            env = int(enviando and d["fase"][k] in ACTIVAS)
            idm = int(d["id"][k]) if round(d["t"][k], 4) in td and np.isfinite(d["id"][k]) else ""
            w.writerow([f"{d['t'][k]:.4f}", f"{math.degrees(d['roll'][k]):.3f}",
                        f"{math.degrees(d['pitch'][k]):.3f}", f"{d['roll_c'][k]:.2f}",
                        f"{d['pitch_c'][k]:.2f}", env, 1, idm])


# ------------------------------------------------------------------ resumen estadistico
def est(vals):
    v = np.array([x for x in vals if x is not None and np.isfinite(x)], float)
    if not len(v):
        return None
    return dict(n=int(len(v)), med=float(np.median(v)), p10=float(np.percentile(v, 10)),
                p90=float(np.percentile(v, 90)), max=float(v.max()), min=float(v.min()))


def wilson(k, n, z=1.96):
    if n == 0:
        return math.nan, math.nan
    p = k / n
    c = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (p + z * z / (2 * n) - c) / (1 + z * z / n), (p + z * z / (2 * n) + c) / (1 + z * z / n)


def agregar(intentos, lat_cam):
    con = [x for x in intentos if x.get("log")]
    at = [x for x in con if x["resultado"] == "aterrizo"]
    g = lambda k, xs=con: est([x.get(k, math.nan) for x in xs])   # noqa: E731
    res = {
        "n_intentos": len(intentos), "n_lazo": len(con),
        "resultados": {r: sum(1 for x in intentos if x["resultado"] == r)
                       for r in sorted({x["resultado"] for x in intentos})},
        "act_T": g("act_T"), "act_tau": g("act_tau"), "act_K": g("act_K"),
        "pert_sesgo": g("pert_sesgo"), "pert_sd": g("pert_sd"), "pert_corr": g("pert_corr"),
        "pert_n_s": sum(x.get("pert_n_s", 0.0) for x in con),
        "det_frac": g("det_frac"), "det_hz": g("det_hz"), "hueco_max": g("hueco_max"),
        "huecos_025_por_min": est([x["huecos_025"] / x["dur"] * 60 for x in con
                                   if "huecos_025" in x and x["dur"] > 5]),
        "edad_med": g("edad_med"), "edad_p95": g("edad_p95"),
        "tel_med": g("tel_med"), "tel_p95": g("tel_p95"), "tel_max": g("tel_max"),
        "lat_cam_med": est([a for a, _ in lat_cam]), "lat_cam_p95": est([b for _, b in lat_cam]),
        "exy_alinear_med": g("exy_alinear_med"),
        "periodo": est([p for x in con for p in x.get("periodos", [])]),
        "n_aterrizajes": len(at),
        "e_xy_est": g("e_xy_est", at), "v_rel_est_abs": est([abs(x["v_rel_est"]) for x in at]),
        "e_xy_real": g("e_xy_real", at), "v_rel_real_abs": est([abs(x["v_rel_real"]) for x in at]),
        "err_est_exy": est([abs(x["e_xy_est"] - x["e_xy_real"]) for x in at]),
        "t_aterrizaje": g("t_aterrizaje", at),
    }
    ok = [x for x in at if np.isfinite(x["e_xy_real"]) and x["e_xy_real"] <= CRITERIOS["e_xy"]
          and abs(x["v_rel_real"]) <= CRITERIOS["v_rel"] and x["t_aterrizaje"] <= CRITERIOS["t"]]
    if any(np.isfinite(x["e_xy_real"]) for x in at):
        res["exito"] = len(ok)
        res["exito_ic95"] = wilson(len(ok), len(intentos))
    return res


# ------------------------------------------------------------------ informe
def fmt(e, k=1.0, dec=2, unidad=""):
    if not e:
        return "—"
    if e["n"] == 1:
        return f"{e['med'] * k:.{dec}f}{unidad}"
    return f"{e['med'] * k:.{dec}f}{unidad} ({e['p10'] * k:.{dec}f}–{e['p90'] * k:.{dec}f}, n={e['n']})"


def margen_con(T, tau, K, wn=MODELO["wn_xy"], zeta=MODELO["zeta_xy"]):
    from analizar_vuelo_f450 import margen
    return margen(wn * wn * K, 2 * zeta * wn * K, tau, T + T_VISION)[1]


def informe(v, ref, cond, freq, carpetas):
    s = ref["condiciones"].get(cond) if ref else None
    nom = ref["condiciones"].get("sin") if ref else None
    L = []
    w = L.append
    w(f"# Vuelo del F450 frente a la simulación\n")
    w(f"Logs: {', '.join(carpetas)}  \nGenerado: {datetime.datetime.now():%Y-%m-%d %H:%M}  \n"
      f"Referencia: campaña B4 en Gazebo, condición **{cond}** "
      f"({s['descripcion'] if s else 'sin referencia'}); "
      f"columna «sin perturbación»: diagnóstico B4 sin `--perturbacion-f450`.  \n"
      "Formato: mediana (p10–p90, n). Las métricas del vuelo y de la simulación salen de la misma receta "
      "(`tools/comparar_vuelo_sim.py`).\n")
    w(f"Intentos: {v['n_intentos']} ({', '.join(f'{k} {n}' for k, n in v['resultados'].items())}); "
      f"con log del lazo: {v['n_lazo']}.\n")

    def fila(nombre, clave, k=1.0, dec=2, unidad="", modelo=None, nota=""):
        w(f"| {nombre} | {fmt(v.get(clave), k, dec, unidad)} | "
          f"{fmt(s.get(clave), k, dec, unidad) if s else '—'} | "
          f"{fmt(nom.get(clave), k, dec, unidad) if nom else '—'} | "
          f"{modelo if modelo is not None else '—'} | {nota} |")

    w("## 1. Respuesta de actitud (comando del script → actitud medida)\n")
    w("| Métrica | Vuelo | Simulación (B4) | Sin perturbación | Modelo del F450 usado | Nota |")
    w("|---|---|---|---|---|---|")
    fila("Retardo T [s]", "act_T", modelo=f"{MODELO['act_T']:.2f}",
         nota="ajuste retardo + 1er orden en ventanas de 1 s (r² > 0.5)")
    fila("Constante de tiempo τ [s]", "act_tau", modelo=f"{MODELO['act_tau']:.2f}")
    fila("Ganancia K (inclinación / pedida)", "act_K", modelo=f"{MODELO['act_K']:.1f}",
         nota="Gazebo da ~1.0; el F450 medido 1.2")
    if v.get("act_T") and v.get("act_tau") and v.get("act_K"):
        mf = margen_con(v["act_T"]["med"], v["act_tau"]["med"], v["act_K"]["med"])
        refs = []
        for c, nombre in ((cond, "simulación, esta condición"), ("sin", "simulación sin perturbación")):
            x = ref["condiciones"].get(c) if ref else None
            if x and x.get("act_T") and x.get("act_tau") and x.get("act_K"):
                refs.append(f"{nombre}: {margen_con(x['act_T']['med'], x['act_tau']['med'], x['act_K']['med']):.1f}°")
        w(f"\n**Margen de fase con la planta ajustada** (ωn {MODELO['wn_xy']}, ζ {MODELO['zeta_xy']}, "
          f"+ {T_VISION * 1000:.0f} ms de visión): vuelo **{mf:.1f}°**; misma receta en "
          + ("; ".join(refs) if refs else "la simulación: —") + ".")
        w("\nEste ajuste se hace en lazo cerrado y sobreestima τ y K: en Gazebo, cuya planta verdadera (escalones) "
          "tiene ~42° de margen (retardo 0.13 s, τ 0.13 s, K 1.0), la receta da los valores de arriba. **El margen del vuelo solo se interpreta frente "
          "a esos números:** si es claramente menor, la planta real es más lenta que la simulada y no conviene subir "
          "ganancias (con vaivén de ~0.4 Hz, `--wn-xy 0.9`). El margen absoluto sale de escalones de actitud en "
          f"hover (modelo actual: {MODELO['margen_fase']}°).")
    else:
        w("\nSin tramos con el script mandando (modo OBSERVAR) o sin ajuste confiable: la respuesta de "
          "actitud sale del grabador con `tools/analizar_vuelo_f450.py` (objetivo → actitud).")

    w("\n## 2. Perturbación horizontal (lo que compensó el control: a_plataforma estimada + integral)\n")
    w("| Métrica | Vuelo | Simulación (B4) | Sin perturbación | Modelo inyectado | Nota |")
    w("|---|---|---|---|---|---|")
    fila("Sesgo por eje [m/s²]", "pert_sesgo", dec=3, modelo=f"{MODELO['pert_sesgo']:.3f}",
         nota="media con el pad a la vista")
    fila("Desviación por eje [m/s²]", "pert_sd", dec=3, modelo=f"{MODELO['pert_sd']:.2f}",
         nota="incluye el ruido del estimador: comparar contra la columna «sin perturbación»")
    fila("Correlación (1/e) [s]", "pert_corr", modelo=f"{MODELO['pert_corr']:.1f}")
    fila("e_xy mediano en la alineación [cm]", "exy_alinear_med", k=100, dec=1,
         nota="estimado por el script")
    w(f"\nTiempo con datos en el vuelo: {v.get('pert_n_s', 0):.0f} s. Con la plataforma moviéndose en "
      "X-Y, la aceleración del zigzag entra en la métrica: comparar con la condición `zz`.")

    w("\n## 3. Detección del pad\n")
    w("| Métrica | Vuelo | Simulación (B4) | Sin perturbación | Modelo | Nota |")
    w("|---|---|---|---|---|---|")
    fila("Detecciones / imágenes", "det_frac", k=100, dec=1, unidad=" %",
         modelo=f"{MODELO['det_frac'] * 100:.0f} % (ráfagas de {MODELO['det_rafaga_cuadros']} cuadros)",
         nota="consola: ID1 + ID2 / imágenes del intento (sin dato con el detector con anillo)")
    fila("Detecciones por segundo [Hz]", "det_hz", dec=1, modelo="≥ 20 (criterio)")
    fila("Hueco máximo sin detección [s]", "hueco_max", modelo="—",
         nota="> 0.5 s fuera del compromiso = pad perdido")
    fila("Huecos > 0.25 s por minuto", "huecos_025_por_min", dec=1)

    w("\n## 4. Latencias\n")
    w("| Métrica | Vuelo | Simulación (B4) | Sin perturbación | Modelo | Nota |")
    w("|---|---|---|---|---|---|")
    fila("Edad de la imagen al procesarla, mediana [ms]", "edad_med", k=1000, dec=0)
    fila("Edad de la imagen al procesarla, p95 [ms]", "edad_p95", k=1000, dec=0,
         nota="> 150 ms: el script lo marca como atraso")
    fila("Latencia de la cámara (llegada − exposición), mediana [ms]", "lat_cam_med", k=1000, dec=0,
         nota="solo en el dron (picamera2)")
    fila("Latencia de la cámara, p95 [ms]", "lat_cam_p95", k=1000, dec=0)
    fila("Edad de la telemetría de altura, mediana [ms]", "tel_med", k=1000, dec=0)
    fila("Edad de la telemetría de altura, p95 [ms]", "tel_p95", k=1000, dec=0,
         modelo=f"{MODELO['tel_p95'] * 1000:.0f}", nota="MAVProxy por UART")
    fila("Edad de la telemetría de altura, máx [ms]", "tel_max", k=1000, dec=0,
         modelo=f"{MODELO['tel_max'] * 1000:.0f}", nota="> 500 ms aborta el descenso")

    w("\n## 5. Frecuencia de la plataforma medida en línea\n")
    w(f"Periodo medido por el script: {fmt(v.get('periodo'), dec=2, unidad=' s')}"
      + (f"; programado: {1 / freq:.2f} s ({freq} Hz)." if freq else "."))

    w("\n## 6. Aterrizaje\n")
    if v["n_aterrizajes"]:
        w("| Métrica | Vuelo (estimado por el script) | Simulación: estimado | Simulación: verdad de Gazebo | Criterio |")
        w("|---|---|---|---|---|")
        w(f"| e_xy al tocar [cm] | {fmt(v.get('e_xy_est'), 100, 1)} | "
          f"{fmt(s.get('e_xy_est'), 100, 1) if s else '—'} | {fmt(s.get('e_xy_real'), 100, 1) if s else '—'} | "
          f"≤ {CRITERIOS['e_xy'] * 100:.0f} (≤ {CRITERIOS['e_xy_deseable'] * 100:.0f} deseable) |")
        w(f"| \\|v_rel\\| al tocar [m/s] | {fmt(v.get('v_rel_est_abs'))} | "
          f"{fmt(s.get('v_rel_est_abs')) if s else '—'} | {fmt(s.get('v_rel_real_abs')) if s else '—'} | "
          f"≤ {CRITERIOS['v_rel']} |")
        w(f"| Tiempo hasta tocar [s] | {fmt(v.get('t_aterrizaje'), dec=1)} | "
          f"{fmt(s.get('t_aterrizaje'), dec=1) if s else '—'} | | ≤ {CRITERIOS['t']:.0f} |")
        if s and s.get("err_est_exy"):
            w(f"\nEn la simulación, |e_xy estimado − e_xy real| al tocar: {fmt(s['err_est_exy'], 100, 1)} cm. "
              "Es la incertidumbre de la columna del vuelo mientras no haya motion capture.")
        if "exito" in v:
            lo, hi = v["exito_ic95"]
            w(f"\nÉxito con verdad externa: {v['exito']}/{v['n_intentos']} (IC95 Wilson {lo * 100:.0f}–{hi * 100:.0f} %).")
    else:
        w("Sin aterrizajes en estos logs.")
    if s:
        w(f"\nResultados de la simulación en esta condición: "
          f"{', '.join(f'{k} {n}' for k, n in s['resultados'].items())}.")
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("referencia", help="generar la referencia desde los logs de Gazebo")
    r.add_argument("carpetas", nargs="+", help="logs/B4 y logs/B4_diag_sin_perturbacion")
    r.add_argument("--salida", default=REF_DEFECTO)
    vu = sub.add_parser("vuelo", help="comparar un vuelo con la referencia")
    vu.add_argument("carpetas", nargs="+", help="carpetas con aterrizaje_*.csv, consola_*.txt y resumen.csv")
    vu.add_argument("--referencia", default=REF_DEFECTO)
    vu.add_argument("--condicion", choices=("z", "zz", "sin"), default="zz")
    vu.add_argument("--freq-plataforma", type=float, default=None)
    vu.add_argument("--salida", default=None, help="guardar el informe (Markdown)")
    vu.add_argument("--json", default=None, help="guardar las metricas por intento")
    vu.add_argument("--exportar-hover", default=None)
    a = ap.parse_args()

    if a.cmd == "referencia":
        grupos = {"z": ("plataforma solo en Z, con todas las perturbaciones del F450", []),
                  "zz": ("Z + zigzag, con todas las perturbaciones del F450", []),
                  "sin": ("Z + zigzag, sin --perturbacion-f450 (diagnóstico)", [])}
        for base in a.carpetas:
            for sub_ in sorted(glob.glob(os.path.join(base, "*"))):
                if not os.path.isdir(sub_):
                    continue
                n = os.path.basename(sub_)
                g = "sin" if "sin_perturbacion" in base else ("zz" if n.startswith("zz") else "z")
                grupos[g][1].append(sub_)
        ref = {"generado": f"{datetime.datetime.now():%Y-%m-%d %H:%M}", "modelo": MODELO,
               "criterios": CRITERIOS, "condiciones": {}}
        for g, (desc, carpetas) in grupos.items():
            if not carpetas:
                continue
            intentos, lat = analizar_carpeta(carpetas)
            agg = agregar(intentos, lat)
            agg["descripcion"] = desc
            agg["carpetas"] = [os.path.relpath(c, RAIZ) for c in carpetas]
            ref["condiciones"][g] = agg
            print(f"{g}: {len(intentos)} intentos, {agg['n_aterrizajes']} aterrizajes; "
                  f"act T {fmt(agg['act_T'])}, tau {fmt(agg['act_tau'])}, K {fmt(agg['act_K'])}; "
                  f"pert sesgo {fmt(agg['pert_sesgo'], dec=3)}, sd {fmt(agg['pert_sd'], dec=3)}; "
                  f"det {fmt(agg['det_frac'], 100, 1)} %")
        os.makedirs(os.path.dirname(os.path.abspath(a.salida)), exist_ok=True)
        json.dump(ref, open(a.salida, "w"), indent=1)
        print("->", a.salida)
        return

    ref = json.load(open(a.referencia)) if os.path.exists(a.referencia) else None
    if ref is None:
        print(f"AVISO: no encontre la referencia {a.referencia}; solo se muestran los datos del vuelo.")
    intentos, lat = analizar_carpeta(a.carpetas, a.exportar_hover)
    if not intentos:
        raise SystemExit("No hay aterrizaje_*.csv ni resumen.csv en " + ", ".join(a.carpetas))
    v = agregar(intentos, lat)
    txt = informe(v, ref, a.condicion, a.freq_plataforma, a.carpetas)
    print(txt)
    if a.salida:
        open(a.salida, "w").write(txt)
        print("Informe:", a.salida)
    if a.json:
        json.dump(intentos, open(a.json, "w"), indent=1, default=float)
    if a.exportar_hover:
        print(f"CSV para analizar_vuelo_f450.py --hover en {a.exportar_hover}")


if __name__ == "__main__":
    main()
