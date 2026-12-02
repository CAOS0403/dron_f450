#!/usr/bin/env python3
r"""
Campana A/B offline: --sync-modo fase (actual) contra --sync-modo tiempo_real (23 nov 2026,
scripts/aterrizaje_tiempo_real.py), N corridas por condicion y modo, en paralelo.

Pad real con el anillo de IDs 10-17 y el detector del dron (--anillo, 23 nov), y mundo con todo
lo medido en el F450 (como tools/regresion_offline.py):
  prueba_offline.py --sensores-f450 --retraso-f450 --actitud-f450 --perturbacion-f450 --vibracion 0.6
  y respuesta vertical ajustada al F450 (vuelos del 23 nov: ~0.3 s de retardo + ~0.5-0.8 s):
  --kv-z 2.0 --tau-z 0.17 (retardo 0.13 + 0.17 + 1/kv 0.5 = ~0.8 s en total)
  aterrizaje: --modelo f450 --salida actitud --fuente-z vz --perdida-f450 --sync
Condiciones (la plataforma nunca se le pasa al control):
  lab      seno 0.126 Hz +-6 cm (la plataforma del laboratorio)
  irreg    --perfil aleatorio 0.08-0.35 Hz, 6 senos, +-10 cm; un mar distinto por corrida
  irreg_fuerte  --perfil aleatorio 0.10-0.30 Hz, 6 senos, +-12.5 cm (toda la carrera)
  seno03   seno 0.3 Hz +-12.5 cm (la condicion mas dura de la simulacion)
  oleaje   --perfil oleaje --preset moderado (solo si oscilar_plataforma.py ya lo tiene)

Uso:
  python3 tools/campana_tiempo_real.py --nombre v1 -n 20 [--condiciones lab irreg] \
      [--modos fase tiempo_real] [-- opciones extra para el modo tiempo_real]
  python3 tools/campana_tiempo_real.py --resumir v1
Logs: logs_offline/tiempo_real/<nombre>/<condicion>__<modo>/ (resumen.csv y CSV por corrida);
tabla: logs_offline/tiempo_real/<nombre>/tabla.md
"""
import argparse
import concurrent.futures as cf
import csv
import math
import os
import subprocess
import sys

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BASE = os.path.join(RAIZ, "logs_offline", "tiempo_real")
MUNDO = ["--anillo", "--sensores-f450", "--retraso-f450", "--actitud-f450", "--perturbacion-f450",
         "--vibracion", "0.6", "--kv-z", "2.0", "--tau-z", "0.17"]
SCRIPT = ["--modelo", "f450", "--salida", "actitud", "--fuente-z", "vz", "--perdida-f450", "--sync"]
CONDICIONES = {
    "lab": lambda k: ["--freq", "0.126", "--amp", "0.06"],
    "irreg": lambda k: ["--perfil", "aleatorio", "--freq", "0.08", "--freq2", "0.35",
                        "--n-comp", "6", "--amp", "0.10", "--semilla", str(100 + k)],
    "irreg_fuerte": lambda k: ["--perfil", "aleatorio", "--freq", "0.10", "--freq2", "0.30",
                               "--n-comp", "6", "--amp", "0.125", "--semilla", str(300 + k)],
    "seno01": lambda k: ["--freq", "0.1", "--amp", "0.125"],
    "seno02": lambda k: ["--freq", "0.2", "--amp", "0.125"],
    "seno03": lambda k: ["--freq", "0.3", "--amp", "0.125"],
    # B5 (25 nov): la plataforma de los vuelos 120-147 (Arduino azar, 0.2-0.5 Hz por ciclo) con 15 cm
    # de carrera; Z sola y con el zigzag por defecto (la velocidad del carro real no esta medida)
    "azar15": lambda k: ["--perfil", "azar", "--freq", "0.2", "--freq2", "0.5", "--amp", "0.075",
                         "--semilla", str(100 + k)],
    "azar15_zz": lambda k: ["--perfil", "azar", "--freq", "0.2", "--freq2", "0.5", "--amp", "0.075",
                            "--semilla", str(100 + k), "--xy", "zigzag", "--xy-vel", "0.10"],
    "seno01_zz": lambda k: ["--freq", "0.1", "--amp", "0.125", "--xy", "zigzag", "--xy-vel", "0.10"],
    "seno02_zz": lambda k: ["--freq", "0.2", "--amp", "0.125", "--xy", "zigzag", "--xy-vel", "0.10"],
    "seno03_zz": lambda k: ["--freq", "0.3", "--amp", "0.125", "--xy", "zigzag", "--xy-vel", "0.10"],
    "oleaje": lambda k: ["--perfil", "oleaje", "--preset", "moderado", "--semilla", str(100 + k)],
}
MODOS = {"fase": ["--sync-modo", "fase"], "tiempo_real": ["--sync-modo", "tiempo_real"]}


MUNDO_B5 = ["--anillo", "--sensores-f450", "--retraso-f450", "--actitud-f450", "--perturbacion-f450",
            "--vibracion", "0.6", "--realismo", "b5"]
MUNDOS = {"b4": MUNDO, "b5": MUNDO_B5}


def correr(trabajo):
    cond, modo, k, extra, dirlog, mundo = trabajo
    os.makedirs(dirlog, exist_ok=True)
    cmd = [sys.executable, os.path.join(RAIZ, "tools", "prueba_offline.py"),
           *CONDICIONES[cond](k), *MUNDOS[mundo], "--semilla-base", str(7919 * k), "--"] + \
        SCRIPT + MODOS[modo] + (extra if modo == "tiempo_real" else []) + \
        ["--etiqueta", f"{cond} | {modo} | k{k}", "--logdir", dirlog]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    ult = [x for x in r.stdout.splitlines() if x.strip()][-1:] or [r.stderr[-300:]]
    return cond, modo, k, ult[0]


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def wilson(k, n, z=1.96):
    if n == 0:
        return math.nan, math.nan
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def pct(xs, q):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    i = (len(xs) - 1) * q
    lo, hi = math.floor(i), math.ceil(i)
    return xs[lo] + (xs[hi] - xs[lo]) * (i - lo)


def exito(f):
    e, v, t = (num(f.get(k)) for k in ("e_xy_real", "v_rel_real", "t_aterrizaje"))
    return f.get("resultado") == "aterrizo" and e is not None and v is not None and \
        e <= 0.10 and abs(v) <= 0.6 and (t or 1e9) <= 90.0


def resumir(nombre):
    raiz = os.path.join(BASE, nombre)
    grupos = {}
    for d in sorted(os.listdir(raiz)):
        ruta = os.path.join(raiz, d, "resumen.csv")
        if os.path.exists(ruta):
            grupos[d] = list(csv.DictReader(open(ruta)))
    cab = ["condicion | modo", "n", "exito (<=10 cm, <=0.6 m/s)", "IC95", "t contacto med / p95 [s]",
           "espera ventana med [s]", "|v_rel| media / p95 [m/s]", "e_xy med / p95 [cm]",
           "abortos", "no aterrizo"]
    filas = []
    for d, fs in grupos.items():
        n = len(fs)
        k = sum(exito(f) for f in fs)
        lo, hi = wilson(k, n)
        at = [f for f in fs if f.get("resultado") == "aterrizo"]
        t = [num(f.get("t_aterrizaje")) for f in at]
        vr = [abs(num(f["v_rel_real"])) for f in at if num(f.get("v_rel_real")) is not None]
        ex = [num(f.get("e_xy_real")) for f in at]
        esp = [num(f.get("t_espera_sync")) for f in at]
        g = lambda x, s=1.0, dd=2: "-" if x is None else f"{x * s:.{dd}f}"  # noqa: E731
        no = {}
        for f in fs:
            if f.get("resultado") != "aterrizo":
                no[f.get("resultado")] = no.get(f.get("resultado"), 0) + 1
        filas.append([d.replace("__", " | "), str(n), f"{k}/{n}", f"{lo * 100:.0f}-{hi * 100:.0f} %",
                      f"{g(pct(t, .5), dd=1)} / {g(pct(t, .95), dd=1)}", g(pct(esp, .5), dd=1),
                      f"{g(sum(vr) / len(vr) if vr else None)} / {g(pct(vr, .95))}",
                      f"{g(pct(ex, .5), 100, 1)} / {g(pct(ex, .95), 100, 1)}",
                      str(sum(int(num(f.get('abortos')) or 0) for f in fs)),
                      ", ".join(f"{a} {b}" for a, b in no.items()) or "-"])
    txt = ["| " + " | ".join(cab) + " |", "|" + "---|" * len(cab)]
    txt += ["| " + " | ".join(r) + " |" for r in filas]
    salida = "\n".join(txt)
    print(salida)
    with open(os.path.join(raiz, "tabla.md"), "w") as f:
        f.write(salida + "\n")
    return salida


def main():
    if "--" in sys.argv:
        k = sys.argv.index("--")
        propios, extra = sys.argv[1:k], sys.argv[k + 1:]
    else:
        propios, extra = sys.argv[1:], []
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", default="ab")
    ap.add_argument("-n", type=int, default=20, help="corridas por condicion y modo")
    ap.add_argument("--condiciones", nargs="+", default=["lab", "irreg", "irreg_fuerte"],
                    choices=list(CONDICIONES))
    ap.add_argument("--modos", nargs="+", default=list(MODOS), choices=list(MODOS))
    ap.add_argument("--paralelo", type=int, default=max(1, (os.cpu_count() or 4) - 4))
    ap.add_argument("--resumir", metavar="NOMBRE")
    ap.add_argument("--mundo", choices=list(MUNDOS), default="b4",
                    help="b5: modelos recalibrados con los vuelos (prueba_offline --realismo b5)")
    a = ap.parse_args(propios)
    if a.resumir:
        resumir(a.resumir)
        return
    raiz = os.path.join(BASE, a.nombre)
    os.makedirs(raiz, exist_ok=True)
    with open(os.path.join(raiz, "comando.txt"), "w") as f:
        f.write(" ".join(sys.argv) + "\n")
    trabajos = [(c, m, k, extra, os.path.join(raiz, f"{c}__{m}"), a.mundo)
                for k in range(a.n) for c in a.condiciones for m in a.modos]
    with cf.ProcessPoolExecutor(a.paralelo) as ex:
        for cond, modo, k, ult in ex.map(correr, trabajos):
            print(f"{cond:7s} {modo:12s} {k:3d}  {ult[-120:]}", flush=True)
    print()
    resumir(a.nombre)


if __name__ == "__main__":
    main()
