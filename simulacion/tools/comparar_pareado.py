#!/usr/bin/env python3
"""Comparacion pareada de dos brazos (A = base, B = cambio) con las mismas semillas (campana B5).

Empareja las filas de resumen.csv por la clave de la corrida:
  offline (tools/campana_tiempo_real.py): etiqueta "<condicion> | <modo> | k<k>"
  Gazebo (tools/campana_gazebo.py --semilla-base): "semilla-<n>" de la etiqueta
y da, por condicion y en total: exito de A y de B (criterio de CLAUDE.md con la verdad: aterrizo,
e_xy <= 10 cm, |v_rel| <= 0.6 m/s, t <= 90 s), discordantes (A si y B no / A no y B si) con la prueba
de McNemar exacta (binomial), |v_rel| y e_xy medianos de los pares que aterrizan en ambos, con la
prueba de signo de la diferencia, y |v_rel| > 0.35 m/s (objetivo del equipo).

Uso:
  python3 tools/comparar_pareado.py logs_offline/tiempo_real/base logs_offline/tiempo_real/mejora
  python3 tools/comparar_pareado.py logs/B5_ab/base logs/B5_ab/mejora
(cada argumento es una carpeta con subcarpetas que tienen resumen.csv, o una con resumen.csv)
"""
import csv
import glob
import math
import os
import re
import sys


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def exito(f):
    e, v, t = num(f.get("e_xy_real")), num(f.get("v_rel_real")), num(f.get("t_aterrizaje"))
    return f.get("resultado") == "aterrizo" and e is not None and e <= 0.10 and v is not None \
        and abs(v) <= 0.6 and t is not None and t <= 90


def clave(f, sub):
    et = f.get("etiqueta", "")
    m = re.search(r"semilla-(\d+)", et)
    if m:
        return "gazebo", int(m.group(1))    # misma semilla = mismo intento en ambos brazos
    m = re.match(r"\s*(.+?) \| .+? \| k(\d+)", et)
    if m:
        return m.group(1), int(m.group(2))
    return None


def leer(raiz):
    out = {}
    rutas = glob.glob(os.path.join(raiz, "*", "resumen.csv")) + glob.glob(os.path.join(raiz, "resumen.csv"))
    for r in rutas:
        sub = os.path.basename(os.path.dirname(r)).split("__")[0]
        for f in csv.DictReader(open(r)):
            k = clave(f, sub)
            if k is not None:
                out[k] = f
    return out


def binom_2colas(k, n):
    if n == 0:
        return 1.0
    k = min(k, n - k)
    p = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def med(x):
    x = sorted(x)
    return x[len(x) // 2] if x else None


def main():
    A, B = leer(sys.argv[1]), leer(sys.argv[2])
    comunes = sorted(set(A) & set(B))
    conds = sorted({c for c, _ in comunes}) + ["TOTAL"]
    print(f"A = {sys.argv[1]}\nB = {sys.argv[2]}\npares: {len(comunes)}\n")
    print("| condicion | n | exito A | exito B | A si B no | A no B si | p McNemar | |v_rel| med A / B (ambos aterrizan) | "
          "B mas lento / mas rapido (p signo) | |v_rel|>0.35 A / B | e_xy med A / B [cm] | abortos A / B |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for c in conds:
        ks = [k for k in comunes if c == "TOTAL" or k[0] == c]
        ea = [exito(A[k]) for k in ks]
        eb = [exito(B[k]) for k in ks]
        b_ = sum(1 for x, y in zip(ea, eb) if x and not y)
        c_ = sum(1 for x, y in zip(ea, eb) if not x and y)
        amb = [k for k in ks if A[k].get("resultado") == "aterrizo" and B[k].get("resultado") == "aterrizo"
               and num(A[k].get("v_rel_real")) is not None and num(B[k].get("v_rel_real")) is not None]
        va = [abs(num(A[k]["v_rel_real"])) for k in amb]
        vb = [abs(num(B[k]["v_rel_real"])) for k in amb]
        menos = sum(1 for x, y in zip(va, vb) if y < x)
        mas = sum(1 for x, y in zip(va, vb) if y > x)
        sa = sum(1 for k in ks if A[k].get("resultado") == "aterrizo" and abs(num(A[k].get("v_rel_real")) or 0) > 0.35)
        sb = sum(1 for k in ks if B[k].get("resultado") == "aterrizo" and abs(num(B[k].get("v_rel_real")) or 0) > 0.35)
        xa = [num(A[k].get("e_xy_real")) for k in ks if A[k].get("resultado") == "aterrizo" and num(A[k].get("e_xy_real")) is not None]
        xb = [num(B[k].get("e_xy_real")) for k in ks if B[k].get("resultado") == "aterrizo" and num(B[k].get("e_xy_real")) is not None]
        aba = sum(int(num(A[k].get("abortos")) or 0) for k in ks)
        abb = sum(int(num(B[k].get("abortos")) or 0) for k in ks)
        f2 = lambda x, s=1: "-" if x is None else f"{x * s:.2f}"  # noqa: E731
        print(f"| {c} | {len(ks)} | {sum(ea)} | {sum(eb)} | {b_} | {c_} | {binom_2colas(b_, b_ + c_):.3f} | "
              f"{f2(med(va))} / {f2(med(vb))} | {menos} / {mas} ({binom_2colas(menos, menos + mas):.3f}) | "
              f"{sa} / {sb} | {f2(med(xa), 100)} / {f2(med(xb), 100)} | {aba} / {abb} |")


if __name__ == "__main__":
    main()
