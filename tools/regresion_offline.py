#!/usr/bin/env python3
r"""
Regresion offline con las condiciones de la campana B4 (CLAUDE.md, reglas de realismo).

Corre en paralelo las 6 celdas 0.1 / 0.2 / 0.3 Hz x (Z sola, Z + zigzag X-Y por defecto),
N corridas por celda, con TODO lo medido en el F450:
  prueba_offline.py --sensores-f450 --retraso-f450 --actitud-f450 --perturbacion-f450
  aterrizaje_pd_ff.py --modelo f450 --salida actitud --fuente-z vz --perdida-f450 --sync
y SIN la frecuencia de la plataforma (el control no la conoce: --estimador ca u otro que
no use --freq). Las semillas dependen solo de (celda, repeticion): dos versiones del codigo
corren las mismas condiciones iniciales (la prueba no es determinista: hilos y reloj).

Exito (criterios del proyecto): aterrizo, e_xy real <= 10 cm, |v_rel| real <= 0.6 m/s,
t <= 90 s y deteccion (pose) >= 20 Hz. Intervalo de Wilson al 95 %.

Uso:
  python3 tools/regresion_offline.py --nombre base
  python3 tools/regresion_offline.py --nombre prueba -- --h-commit 0.30   # opciones extra del script
  python3 tools/regresion_offline.py --resumir base prueba                # tabla comparativa
Logs: logs_offline/regresion/<nombre>/<celda>/; tabla: logs_offline/regresion/<nombre>/tabla.txt
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import zlib

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE = os.path.join(RAIZ, "logs_offline", "regresion")
# --vibracion 0.6 (17 nov): ruido de la medicion X-Y ajustado a Gazebo con el F450 (no medido en
# el dron real). Sin el, la prueba offline daba e_xy mediano de ~4 cm y 34/36 cuando Gazebo daba
# ~11 cm; con 0.6 grados, la dispersion de la aceleracion estimada (0.28-0.32 m/s^2) y el e_xy
# (10-12 cm) son los de Gazebo (logs_offline/calib_vib)
MUNDO_F450 = ["--sensores-f450", "--retraso-f450", "--actitud-f450", "--perturbacion-f450",
              "--vibracion", "0.6"]
SCRIPT_F450 = ["--modelo", "f450", "--salida", "actitud", "--fuente-z", "vz", "--perdida-f450",
               "--sync"]
FRECUENCIAS = (0.1, 0.2, 0.3)
PLATAFORMAS = (("z", []), ("zz", ["--xy", "zigzag"]))


def celdas(freqs):
    for f in freqs:
        for clave, xy in PLATAFORMAS:
            yield f"{clave}_{f}", f, xy


def wilson(k, n, z=1.96):
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def exito(f):
    e, v, t, hz = (num(f.get(k)) for k in ("e_xy_real", "v_rel_real", "t_aterrizaje", "tasa_det"))
    if f.get("resultado") != "aterrizo":
        return False, f.get("resultado")
    fallas = []
    if e is None or e > 0.10:
        fallas.append("e_xy")
    if v is None or abs(v) > 0.6:
        fallas.append("v_rel")
    if t is None or t > 90.0:
        fallas.append("tiempo")
    if hz is None or hz < 20.0:
        fallas.append("pose<20Hz")
    return not fallas, "+".join(fallas)


def fase_contacto(ruta_log, f_plat):
    """Fase de la plataforma al tocar [grados] (0 = cruce de la media subiendo, 90 = cresta),
    con la verdad del simulador (solo evaluacion)."""
    try:
        filas = list(csv.DictReader(open(ruta_log)))
    except OSError:
        return None
    zs = [num(r.get("gt_plat_U")) for r in filas]
    zs = [z for z in zs if z is not None]
    if not zs or f_plat <= 0:
        return None
    zm = 0.5 * (max(zs) + min(zs))
    r = filas[-1]
    z, vz = num(r.get("gt_plat_U")), num(r.get("gt_plat_vU"))
    if z is None or vz is None:
        return None
    return math.degrees(math.atan2(z - zm, vz / (2 * math.pi * f_plat))) % 360


def correr(a, extra):
    dir_v = os.path.join(BASE, a.nombre)
    procs = []
    for clave, f, xy in celdas(a.freqs):
        d = os.path.join(dir_v, clave)
        os.makedirs(d, exist_ok=True)
        script = SCRIPT_F450 + extra + ["--logdir", d, "--etiqueta", f"{a.nombre} {clave}"]
        crc = zlib.crc32(" ".join(script).encode()) % 997
        semilla_celda = 20000 + 100 * int(round(f * 10)) + (50 if xy else 0)
        cmd = [sys.executable, os.path.join(RAIZ, "tools", "prueba_offline.py"), "--freq", str(f),
               *xy, "--repeticiones", str(a.reps), "--semilla-base", str(semilla_celda - crc),
               *MUNDO_F450, *(a.mundo_extra or []), "--", *script]
        salida = open(os.path.join(d, "salida.txt"), "w")
        env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
        procs.append((clave, subprocess.Popen(cmd, stdout=salida, stderr=subprocess.STDOUT, cwd=RAIZ,
                                              env=env)))
    for clave, p in procs:
        p.wait()
        print(f"  {clave}: terminado (codigo {p.returncode})", flush=True)


def resumen(nombre, freqs):
    dir_v = os.path.join(BASE, nombre)
    filas_tabla = []
    for clave, f, xy in celdas(freqs):
        d = os.path.join(dir_v, clave)
        ruta = os.path.join(d, "resumen.csv")
        if not os.path.exists(ruta):
            continue
        fs = list(csv.DictReader(open(ruta)))
        n = len(fs)
        ok = [exito(x) for x in fs]
        k = sum(1 for o, _ in ok if o)
        lo, hi = wilson(k, n)
        at = [x for x in fs if x.get("resultado") == "aterrizo"]
        exy = sorted(num(x.get("e_xy_real")) * 100 for x in at if num(x.get("e_xy_real")) is not None)
        vr = sorted(abs(num(x.get("v_rel_real"))) for x in at if num(x.get("v_rel_real")) is not None)
        rmsh = sorted(num(x.get("rms_h")) * 100 for x in at if num(x.get("rms_h")) is not None)
        tt = sorted(num(x.get("t_aterrizaje")) for x in at if num(x.get("t_aterrizaje")) is not None)
        ab = sum(int(num(x.get("abortos")) or 0) for x in fs)
        fases = []
        for x in fs:
            if x.get("resultado") == "aterrizo" and x.get("log"):
                ph = fase_contacto(os.path.join(d, x["log"]), f)
                if ph is not None:
                    fases.append(ph)
        motivos = {}
        for o, m in ok:
            if not o:
                motivos[m] = motivos.get(m, 0) + 1
        med = lambda v: v[len(v) // 2] if v else math.nan    # noqa: E731
        filas_tabla.append(dict(
            celda=clave, n=n, exito=f"{k}/{n}", ic=f"{lo * 100:3.0f}-{hi * 100:3.0f} %",
            exy=f"{med(exy):4.1f}/{max(exy) if exy else math.nan:4.1f}",
            vrel=f"{med(vr):.2f}/{max(vr) if vr else math.nan:.2f}",
            rmsh=f"{med(rmsh):4.1f}", t=f"{med(tt):5.1f}", abortos=str(ab),
            fase=" ".join(f"{p:.0f}" for p in fases) if f > 0 else "-",
            fallas=", ".join(f"{m} {c}" for m, c in motivos.items()) or "-"))
    return filas_tabla


def imprimir(nombre, tabla, archivo=None):
    cab = ["celda", "n", "exito", "ic", "exy", "vrel", "rmsh", "t", "abortos", "fallas", "fase"]
    tit = ["celda", "n", "exito", "IC95", "e_xy med/max [cm]", "|v_rel| med/max", "RMS_h [cm]",
           "t med [s]", "abortos", "fallas", "fase del contacto [grados]"]
    anchos = [max(len(t), *(len(str(r[c])) for r in tabla)) if tabla else len(t) for t, c in zip(tit, cab)]
    lineas = [f"== {nombre}  (exito: aterrizo, e_xy <= 10 cm, |v_rel| <= 0.6 m/s, t <= 90 s, pose >= 20 Hz)",
              "  ".join(t.ljust(w) for t, w in zip(tit, anchos)),
              "  ".join("-" * w for w in anchos)]
    for r in tabla:
        lineas.append("  ".join(str(r[c]).ljust(w) for c, w in zip(cab, anchos)))
    k = sum(int(r["exito"].split("/")[0]) for r in tabla)
    n = sum(int(r["n"]) for r in tabla)
    lo, hi = wilson(k, n)
    lineas.append(f"TOTAL {k}/{n} ({lo * 100:.0f}-{hi * 100:.0f} %)")
    txt = "\n".join(lineas)
    print(txt)
    if archivo:
        with open(archivo, "w") as fh:
            fh.write(txt + "\n")


def main():
    extra = []
    argv = sys.argv[1:]
    if "--" in argv:
        k = argv.index("--")
        argv, extra = argv[:k], argv[k + 1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", help="nombre de la version (carpeta de logs)")
    ap.add_argument("--reps", type=int, default=6)
    ap.add_argument("--mundo-extra", nargs="+", default=None,
                    help="opciones extra de prueba_offline.py (el mundo), p. ej. --perturbacion-visible; "
                         "las semillas no cambian")
    ap.add_argument("--freqs", type=float, nargs="+", default=list(FRECUENCIAS))
    ap.add_argument("--resumir", nargs="+", metavar="NOMBRE", help="solo imprimir las tablas")
    a = ap.parse_args(argv)
    if a.resumir:
        for nombre in a.resumir:
            imprimir(nombre, resumen(nombre, a.freqs))
            print()
        return
    if not a.nombre:
        ap.error("--nombre es obligatorio")
    if "--freq" in extra:
        raise SystemExit("No le pases --freq al control: no conoce la frecuencia de la plataforma.")
    print(f"Regresion '{a.nombre}': {len(a.freqs) * 2} celdas x {a.reps} corridas, extra: {extra}", flush=True)
    correr(a, extra)
    imprimir(a.nombre, resumen(a.nombre, a.freqs), os.path.join(BASE, a.nombre, "tabla.txt"))


if __name__ == "__main__":
    main()
