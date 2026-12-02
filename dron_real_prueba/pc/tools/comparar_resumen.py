#!/usr/bin/env python3
"""
Tabla de comparacion a partir de resumen.csv (una fila por corrida).

Agrupa por estimador + etiqueta (o frecuencia, si no hay etiqueta) y calcula:
  - tasa de exito: aterrizajes que cumplen los criterios / corridas, con el
    intervalo de Wilson al 95 % (el mismo que se reportara en el paper);
  - mediana y peor caso de e_xy, |v_rel| y RMS de altura;
  - mediana del tiempo de aterrizaje y de la espera de la cresta;
  - plataforma que se traslada (8 nov 2026): RMS de e_xy real en descenso y compromiso,
    velocidad lateral relativa al contacto y abortos.
Criterios (los del proyecto): aterrizo, e_xy real <= 5 cm, |v_rel| real <= 0.6 m/s,
t <= 90 s. Se pueden cambiar con --exy y --vrel.

Uso:
  python3 tools/comparar_resumen.py                       # logs/resumen.csv (Gazebo)
  python3 tools/comparar_resumen.py logs_offline/resumen.csv
  python3 tools/comparar_resumen.py --desde "2026-11-02 21:00"  # solo corridas desde esa fecha y hora
"""
import argparse
import collections
import csv
import math
import os

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def wilson(k, n, z=1.96):
    if n == 0:
        return math.nan, math.nan
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    m = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, c - m), min(1.0, c + m)


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def mediana(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ruta", nargs="?", default=os.path.join(RAIZ, "logs", "resumen.csv"))
    ap.add_argument("--exy", type=float, default=0.05, help="criterio de e_xy [m]")
    ap.add_argument("--vrel", type=float, default=0.6, help="criterio de |v_rel| [m/s]")
    ap.add_argument("--tmax", type=float, default=90.0)
    ap.add_argument("--desde", default="", help="fecha minima (texto, p. ej. '2026-11-02 21:00')")
    ap.add_argument("--csv", help="guardar la tabla tambien en este CSV")
    a = ap.parse_args()

    filas = [f for f in csv.DictReader(open(a.ruta)) if f.get("fecha", "") >= a.desde]
    if not filas:
        raise SystemExit("Sin corridas")
    grupos = collections.OrderedDict()
    for f in filas:
        est = f.get("estimador") or "armonico"
        cond = f.get("etiqueta") or ", ".join(x for x in (
            f"f = {f.get('freq')} Hz" if f.get("freq") else "", f.get("modo", "")) if x)
        if est not in cond:
            cond = f"{cond} | {est}"
        grupos.setdefault(cond, []).append(f)

    cab = ["condicion", "n", "exito", "IC95", "e_xy med/max [cm]", "|v_rel| med/max",
           "RMS_h med [cm]", "RMS_xy med [cm]", "v_xy med/max", "abortos", "t med [s]",
           "espera med [s]", "no aterrizo"]
    tabla = []
    for cond, fs in sorted(grupos.items()):
        n = len(fs)
        ok = 0
        for f in fs:
            e, v, t = num(f.get("e_xy_real")), num(f.get("v_rel_real")), num(f.get("t_aterrizaje"))
            if f.get("resultado") == "aterrizo" and e is not None and v is not None and \
                    e <= a.exy and abs(v) <= a.vrel and (t or 1e9) <= a.tmax:
                ok += 1
        lo, hi = wilson(ok, n)
        exy = [num(f.get("e_xy_real")) for f in fs]
        vr = [abs(num(f.get("v_rel_real"))) if num(f.get("v_rel_real")) is not None else None
              for f in fs]
        vxy = [num(f.get("v_rel_xy_real")) for f in fs]
        fmt = lambda x, k=1.0, d=1: "-" if x is None else f"{x * k:.{d}f}"  # noqa: E731
        no_at = collections.Counter(f["resultado"] for f in fs if f.get("resultado") != "aterrizo")
        tabla.append([
            cond, str(n), f"{ok}/{n}", f"{lo * 100:.0f}-{hi * 100:.0f} %",
            f"{fmt(mediana(exy), 100)} / {fmt(max([x for x in exy if x is not None], default=None), 100)}",
            f"{fmt(mediana(vr), d=2)} / {fmt(max([x for x in vr if x is not None], default=None), d=2)}",
            fmt(mediana([num(f.get('rms_h')) for f in fs]), 100),
            fmt(mediana([num(f.get('rms_xy_real')) for f in fs]), 100),
            f"{fmt(mediana(vxy), d=2)} / {fmt(max([x for x in vxy if x is not None], default=None), d=2)}",
            str(sum(int(num(f.get('abortos')) or 0) for f in fs)),
            fmt(mediana([num(f.get('t_aterrizaje')) for f in fs if f.get("resultado") == "aterrizo"])),
            fmt(mediana([num(f.get('t_espera_sync')) for f in fs])),
            ", ".join(f"{k} {c}" for k, c in no_at.items()) or "-"])

    anchos = [max(len(r[i]) for r in tabla + [cab]) for i in range(len(cab))]
    linea = lambda r: "  ".join(x.ljust(w) for x, w in zip(r, anchos))  # noqa: E731
    print(f"{a.ruta}: {len(filas)} corridas. Exito = aterrizo con e_xy <= {a.exy * 100:.0f} cm, "
          f"|v_rel| <= {a.vrel} m/s, t <= {a.tmax:.0f} s (verdad de Gazebo)\n")
    print(linea(cab))
    print("  ".join("-" * w for w in anchos))
    for r in tabla:
        print(linea(r))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(cab)
            w.writerows(tabla)
        print(f"\nTabla: {a.csv}")


if __name__ == "__main__":
    main()
