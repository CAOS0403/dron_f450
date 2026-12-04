"""Secciones 8.2 y 9.3: mensajes de estado del autopiloto por sesion del grabador.

Lista, por sesion, la version de ArduCopter que reporta el autopiloto y los avisos de perdida de empuje,
failsafes de bateria y de radio (sin los mensajes PreArm), con su tiempo t_mono.
"""
import csv
import glob
import os
import re

import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
from comun_vuelos import RAIZ

PATRON = re.compile(r"ArduCopter V|Thrust|Battery|Radio Failsafe")
for d in sorted(glob.glob(str(RAIZ / "vuelos_*"))):
    for sd in sorted(glob.glob(d + "/grabador/sesion_*")):
        f = sd + "/STATUSTEXT.csv"
        if not os.path.exists(f):
            continue
        filas = list(csv.DictReader(open(f)))
        if not filas:
            continue
        col = [c for c in filas[0] if c.lower() in ("text", "msg")][0]
        hits = [(r["t_mono"], r[col]) for r in filas if PATRON.search(r[col]) and "PreArm" not in r[col]]
        if hits:
            print(os.path.basename(d), os.path.basename(sd))
            for t, txt in hits:
                print(f"   t = {float(t):.1f} s  {txt}")
