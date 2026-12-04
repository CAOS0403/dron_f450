"""Secciones 5.3 y 8.2: cobertura de la camara antes del contacto y velocidad de la plataforma al tocar.

Para cada aterrizaje registrado de los sets 1-3 (el contacto declarado es la ultima fila del CSV del intento):
- tiempo entre la ultima medicion nueva de la camara (cambio de h_cam) y el contacto, y altura h_cam en ese momento;
- pendiente de la altura del pad (pU - h_cam) con solo mediciones nuevas en los ultimos 0.6 s, cuando hay al
  menos seis que abarcan mas de 0.3 s.
"""
import statistics as st

import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
from comun_vuelos import aterrizajes, leer_csv, num


def cuantil(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(p * (len(v) - 1))))]


huecos, alturas, pendientes = [], [], []
for s in "123":
    for _, _, p in aterrizajes(s):
        r = leer_csv(p)
        nuevas, prev = [], None
        for x in r:
            h = num(x["h_cam"])
            if h is not None and h != prev:
                nuevas.append(x)
            prev = h
        if not nuevas:
            continue
        t_fin = num(r[-1]["t"])
        huecos.append(t_fin - num(nuevas[-1]["t"]))
        alturas.append(num(nuevas[-1]["h_cam"]))
        pts = [(num(x["t"]), num(x["pU"]) - num(x["h_cam"])) for x in nuevas
               if t_fin - num(x["t"]) <= 0.6 and num(x["pU"]) is not None]
        if len(pts) >= 6 and pts[-1][0] - pts[0][0] > 0.3:
            mt = st.mean(a for a, _ in pts)
            mz = st.mean(b for _, b in pts)
            pendientes.append(sum((a - mt) * (b - mz) for a, b in pts) / sum((a - mt) ** 2 for a, _ in pts))

print(f"Aterrizajes registrados: {len(huecos)}")
print(f"Ultima medicion nueva antes del contacto: mediana {st.median(huecos):.2f} s, p90 {cuantil(huecos, 0.9):.2f} s")
print(f"Altura de la camara en esa medicion: mediana {st.median(alturas):.3f} m, p90 {cuantil(alturas, 0.9):.3f} m")
mag = [abs(v) for v in pendientes]
print(f"Reconstruccion estricta posible en {len(pendientes)}: |v_pad| mediana {st.median(mag):.3f} m/s, "
      f"p90 {cuantil(mag, 0.9):.3f} m/s")
