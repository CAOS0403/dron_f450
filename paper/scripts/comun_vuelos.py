"""Utilidades comunes para los scripts del paper: rutas, sets de parametros y lectura de logs."""
import csv
import glob
import os
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]

# Carpetas de vuelo de cada set de parametros (sesiones 120-136, 137-147 y 148-168).
SETS = {
    "1": ["vuelos_20261123_sesion120_132", "vuelos_20261124_sesion133_136"],
    "2": ["vuelos_20261124_sesion137_147"],
    "3": ["vuelos_20261126_sesion148_168"],
}


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def aterrizajes(set_id):
    """Devuelve (carpeta, fila de resumen.csv, ruta del CSV del intento) de cada aterrizaje registrado."""
    out = []
    for d in SETS[set_id]:
        for res in glob.glob(str(RAIZ / d / "**" / "resumen.csv"), recursive=True):
            base = os.path.dirname(res)
            for row in csv.DictReader(open(res)):
                if row.get("resultado") != "aterrizo" or not row.get("log"):
                    continue
                p = os.path.join(base, row["log"])
                if os.path.exists(p):
                    out.append((RAIZ / d, row, p))
    return out


def leer_csv(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def serie(p, cols):
    """Lee un CSV del grabador: tiempos t_mono y tuplas con las columnas pedidas."""
    t, v = [], []
    with open(p) as f:
        for x in csv.DictReader(f):
            tm = num(x.get("t_mono"))
            if tm is None:
                continue
            t.append(tm)
            v.append(tuple(x.get(c) for c in cols))
    return t, v
