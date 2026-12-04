"""Seccion 9.2 ("How the gate lowered the speed"): mecanismo de la ablacion B6.

Lee simulacion/resultados_offline/campana_B6_corridas.csv (una fila por corrida) y calcula:
- velocidad vertical del dron y de la plataforma al tocar, por brazo (v_dron = v_rel + v_plataforma);
- correlacion entre la v_rel predicha en el ultimo compromiso y la real, por brazo;
- corridas del brazo C con prediccion mayor a 0.35 m/s y su velocidad real;
- abortos durante el compromiso y tiempo medio de aterrizaje.
"""
import statistics as st

import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
from comun_vuelos import RAIZ, leer_csv, num

filas = leer_csv(RAIZ / "simulacion" / "resultados_offline" / "campana_B6_corridas.csv")
por = {(r["arm"], r["seed"]): r for r in filas}
semillas = sorted({r["seed"] for r in filas})

for brazo in "ABC":
    rs = [por[(brazo, s)] for s in semillas]
    vrel = [num(r["v_rel_ms"]) for r in rs]
    vpl = [num(r["vz_platform_ms"]) for r in rs]
    vdron = [a + b for a, b in zip(vrel, vpl)]
    pred = [num(r["v_rel_predicted_ms"]) for r in rs]
    pares = [(p, a) for p, a in zip(pred, vrel) if p is not None and a is not None]
    corr = st.correlation([p for p, _ in pares], [a for _, a in pares])
    abort_comp = [num(r["aborts_compromiso"]) for r in rs]
    t_land = [num(r["t_land_s"]) for r in rs]
    print(f"Brazo {brazo}: vz dron al tocar (mediana) {st.median(vdron):+.3f} m/s; "
          f"vz plataforma {st.median(vpl):+.3f} m/s; correlacion prevista-real {corr:+.2f} (n={len(pares)}); "
          f"prevista {min(p for p, _ in pares):+.2f} a {max(p for p, _ in pares):+.2f} m/s; "
          f"abortos en compromiso {sum(abort_comp):.0f} en {sum(1 for a in abort_comp if a > 0)} corridas; "
          f"tiempo de aterrizaje: mediana {st.median(t_land):.1f} s, media {st.mean(t_land):.1f} s")

print("Brazo C, corridas con |v_rel| prevista > 0.35 m/s:")
for s in semillas:
    r = por[("C", s)]
    if abs(num(r["v_rel_predicted_ms"])) > 0.35:
        print(f"  semilla {s}: prevista {abs(num(r['v_rel_predicted_ms'])):.3f}, real {abs(num(r['v_rel_ms'])):.3f} m/s")
