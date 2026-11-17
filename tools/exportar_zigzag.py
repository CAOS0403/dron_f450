#!/usr/bin/env python3
"""
Exporta el zigzag de la plataforma (scripts/trayectoria_xy.py) para construir o
programar la plataforma real, con las mismas opciones --xy-* de oscilar_plataforma.py.

Genera en --salida (por defecto ./zigzag/):
  zigzag_vertices.csv  vertices del circuito en orden [mm], desde el primero despues
                       del centro; el circuito se repite (el ultimo vuelve al primero)
  zigzag_perfil.csv    t [s], x, y [mm], vx, vy [mm/s], ax, ay [mm/s^2] cada --dt s,
                       desde el centro y durante --ciclos vueltas
  zigzag.png           recorrido y velocidad

Cada tramo es una recta con perfil trapezoidal que arranca y termina en reposo, asi
que en un controlador de motores a pasos basta mover los dos ejes a la vez de un
vertice al siguiente (interpolacion lineal) con velocidad maxima --xy-vel y
aceleracion --xy-acel sobre la trayectoria. Ejes: x = direccion de avance
(Este en Gazebo), y = lateral (Norte); --xy-angulo los gira.

Ejemplo:
  python3 tools/exportar_zigzag.py --xy-vel 0.10 --xy-largo 1.60 --xy-ancho 0.90
"""
import argparse
import csv
import math
import os
import sys

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))
import trayectoria_xy  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    trayectoria_xy.agregar_argumentos(ap)
    ap.add_argument("--dt", type=float, default=0.02, help="paso del perfil [s]")
    ap.add_argument("--ciclos", type=float, default=1.0, help="vueltas del circuito en el perfil")
    ap.add_argument("--salida", default="zigzag", help="carpeta de salida")
    a = ap.parse_args()
    a.xy = "zigzag"
    tr = trayectoria_xy.crear_trayectoria(a)
    os.makedirs(a.salida, exist_ok=True)
    print(tr.descripcion())
    ex, ey = tr.extension()
    print(f"Recorrido maximo: |x| {ex * 1000:.0f} mm, |y| {ey * 1000:.0f} mm")

    with open(os.path.join(a.salida, "zigzag_vertices.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["k", "x_mm", "y_mm"])
        for k, (x, y) in enumerate(tr.ciclo):
            w.writerow([k, f"{x * 1000:.1f}", f"{y * 1000:.1f}"])

    T = tr.t_entrada + a.ciclos * tr.periodo + tr.retraso
    n = int(T / a.dt) + 1
    ts, xs, ys, vs = [], [], [], []
    with open(os.path.join(a.salida, "zigzag_perfil.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_mm", "y_mm", "vx_mm_s", "vy_mm_s", "ax_mm_s2", "ay_mm_s2"])
        for k in range(n):
            t = k * a.dt
            x, y, vx, vy, ax_, ay_ = tr(t)
            w.writerow([f"{t:.3f}"] + [f"{v * 1000:.2f}" for v in (x, y, vx, vy, ax_, ay_)])
            ts.append(t)
            xs.append(x)
            ys.append(y)
            vs.append(math.hypot(vx, vy))
    print(f"{len(tr.ciclo)} vertices, ciclo de {tr.periodo:.1f} s; perfil de {T:.1f} s en {a.salida}/")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
    ax[0].plot([x * 1000 for x in xs], [y * 1000 for y in ys], lw=1.2)
    ax[0].plot([p[0] * 1000 for p in tr.ciclo], [p[1] * 1000 for p in tr.ciclo], "o", ms=4)
    for k, p in enumerate(tr.ciclo):
        ax[0].annotate(str(k), (p[0] * 1000, p[1] * 1000), textcoords="offset points", xytext=(4, 4),
                       fontsize=8)
    ax[0].set_aspect("equal")
    ax[0].set_xlabel("x [mm]")
    ax[0].set_ylabel("y [mm]")
    ax[0].set_title("Recorrido (0 = primer vertice)")
    ax[0].grid(alpha=0.3)
    ax[1].plot(ts, [v * 1000 for v in vs])
    ax[1].set_xlabel("t [s]")
    ax[1].set_ylabel("velocidad [mm/s]")
    ax[1].set_title("Velocidad sobre la trayectoria")
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(a.salida, "zigzag.png"), dpi=100)


if __name__ == "__main__":
    main()
