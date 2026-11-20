#!/usr/bin/env python3
"""
Evalua en el momento las salidas de prueba_camara.py para pruebas_banco.sh.

  python3 evaluar.py pos ARCHIVO
      medianas de adelante / derecha / abajo / px / ID de una posicion quieta
  python3 evaluar.py b2 CENTRO NARIZ DERECHA
      PASA si 'adelante' crece hacia la nariz y 'derecha' crece hacia la derecha
  python3 evaluar.py b3 ARCHIVO DISTANCIA_CINTA_M
      distancia lente-pad que calcula la vision contra la cinta
  python3 evaluar.py c2 NIVEL ROLL NIVEL2 PITCH
      cuanto se mueve la posicion 'nivelado' al inclinar el dron (debe ser poco)
"""
import json
import math
import os
import re
import statistics as st
import sys

RE = re.compile(r"^ID (\d) \((\d+) px\): adelante\s+([-+\d.]+) cm\s+derecha\s+([-+\d.]+) cm\s+abajo\s+([-+\d.]+) cm")
RE_NIV = re.compile(r"roll\s+([-+\d.]+) pitch\s+([-+\d.]+) -> nivelado adelante\s+([-+\d.]+) derecha\s+([-+\d.]+)")
RE_DET = re.compile(r"Detecciones:\s+([\d.]+) Hz\s+\(ID1 (\d+), ID2 (\d+)\)")
CONFIG = os.path.expanduser("~/dron_f450_sim/real/config_dron.json")


def leer(ruta):
    filas = []
    det = None
    for linea in open(ruta, errors="replace"):
        m = RE.match(linea.strip())
        if m:
            f = dict(id=int(m[1]), px=float(m[2]), adelante=float(m[3]), derecha=float(m[4]), abajo=float(m[5]))
            n = RE_NIV.search(linea)
            if n:
                f.update(roll=float(n[1]), pitch=float(n[2]), niv_adelante=float(n[3]), niv_derecha=float(n[4]))
            filas.append(f)
        d = RE_DET.search(linea)
        if d:
            det = (float(d[1]), int(d[2]), int(d[3]))
    return filas, det


def med(filas, k):
    v = [f[k] for f in filas if k in f]
    return st.median(v) if v else float("nan")


def pos(ruta, imprimir=True):
    filas, det = leer(ruta)
    grandes = [f for f in filas if f["id"] == 1]
    if len(grandes) >= 3:      # el ID 2 (2 cm) a mas de ~0.4 m sale con 30-40 px y su pose es poco confiable
        filas = grandes
    elif filas and imprimir:
        print("    >>> AVISO: solo se vio el ID 2 (chico): el ID 1 quedo fuera de la imagen. Mueve el pad menos "
              "o sube la camara.")
    r = {k: med(filas, k) for k in ("adelante", "derecha", "abajo", "px", "roll", "pitch", "niv_adelante", "niv_derecha")}
    ids = [f["id"] for f in filas]
    r["id"] = max(set(ids), key=ids.count) if ids else None
    r["n"] = len(filas)
    r["det"] = det
    if imprimir:
        if not filas:
            print("    >>> SIN DETECCIONES: el pad no se vio. Revisa el video y repite.")
        else:
            txt = (f"    >>> ID {r['id']}  adelante {r['adelante']:+.1f} cm   derecha {r['derecha']:+.1f} cm   "
                   f"abajo {r['abajo']:.1f} cm   ({r['px']:.0f} px)")
            if r["roll"] == r["roll"]:
                txt += (f"\n    >>> roll {r['roll']:+.1f}  pitch {r['pitch']:+.1f}  ->  nivelado adelante "
                        f"{r['niv_adelante']:+.1f}  derecha {r['niv_derecha']:+.1f}")
            print(txt)
    return r


def b2(c, n, d):
    c, n, d = pos(c, False), pos(n, False), pos(d, False)
    if min(c["n"], n["n"], d["n"]) == 0:
        print("  B2: FALTAN DATOS (alguna posicion sin detecciones). Repite B2.")
        return
    da = n["adelante"] - c["adelante"]
    dd = d["derecha"] - c["derecha"]
    for nom, x in (("NARIZ", n), ("DERECHA", d)):
        mov = ((x["adelante"] - c["adelante"]) ** 2 + (x["derecha"] - c["derecha"]) ** 2) ** 0.5
        if mov < 10:
            print(f"  AVISO: en la posicion {nom} el pad solo se movio {mov:.0f} cm del centro (debe ser ~15 cm).")
        if abs(x["abajo"] - c["abajo"]) > 5:
            print(f"  AVISO: en la posicion {nom} el pad cambio de altura {x['abajo'] - c['abajo']:+.0f} cm: deslizalo por el piso.")
    ok_a, ok_d = da > 8, dd > 8
    print(f"  Hacia la NARIZ:   'adelante' cambio {da:+.1f} cm  -> {'BIEN' if ok_a else 'MAL (debia crecer)'}")
    print(f"  Hacia la DERECHA: 'derecha'  cambio {dd:+.1f} cm  -> {'BIEN' if ok_d else 'MAL (debia crecer)'}")
    if ok_a and ok_d:
        print("  B2: PASA. arriba_imagen esta bien.")
    elif da < -8 and dd < -8:
        print("  B2: FALLA, los dos al reves (180 grados). Confirma que usaste la flecha de la Pixhawk como nariz.")
    else:
        print("  B2: FALLA o dudoso. Confirma la nariz (flecha de la Pixhawk) y que moviste el pad unos 20 cm.")


def b3(ruta, cinta):
    r = pos(ruta, False)
    try:
        t_z = json.load(open(CONFIG))["camara"]["t_cam_m"][2]
    except Exception:
        t_z = 0.10
    if r["n"] == 0:
        print(f"    >>> cinta {float(cinta) * 100:.0f} cm: SIN DETECCIONES")
        return
    lente = r["abajo"] - t_z * 100
    hz = f"{r['det'][0]:.0f} det/s (ID1 {r['det'][1]}, ID2 {r['det'][2]})" if r["det"] else ""
    dif = lente - float(cinta) * 100
    aviso = "" if abs(dif) < max(3, 0.1 * float(cinta) * 100) else "   <<< NO COINCIDE con la cinta: revisa que midas desde el LENTE"
    print(f"    >>> cinta {float(cinta) * 100:.0f} cm   vision: lente-pad {lente:.1f} cm (dif {dif:+.1f})   "
          f"usa ID {r['id']} de {r['px']:.0f} px   {hz}{aviso}")


def c2(nivel, roll, nivel2, pitch):
    p = [pos(x, False) for x in (nivel, roll, nivel2, pitch)]
    if min(x["n"] for x in p) == 0:
        print("  C2: FALTAN DATOS (alguna postura sin detecciones). Repite C2.")
        return
    if any(x["roll"] != x["roll"] for x in p):
        print("  C2: sin actitud del Pixhawk (MAVLink). Revisa que el Pixhawk este conectado.")
        return
    ref = p[0]
    for nom, x in (("ROLL", p[1]), ("NIVEL", p[2]), ("PITCH", p[3])):
        sin = ((x["adelante"] - ref["adelante"]) ** 2 + (x["derecha"] - ref["derecha"]) ** 2) ** 0.5
        con = ((x["niv_adelante"] - ref["niv_adelante"]) ** 2 + (x["niv_derecha"] - ref["niv_derecha"]) ** 2) ** 0.5
        inc = max(abs(x["roll"] - ref["roll"]), abs(x["pitch"] - ref["pitch"]))
        print(f"  {nom:5s}: inclinacion {inc:4.1f} grados   se movio sin compensar {sin:5.1f} cm   "
              f"nivelado {con:5.1f} cm")
    for nom, x in (("ROLL", p[1]), ("PITCH", p[3])):
        inc = max(abs(x["roll"] - ref["roll"]), abs(x["pitch"] - ref["pitch"]))
        sin = ((x["adelante"] - ref["adelante"]) ** 2 + (x["derecha"] - ref["derecha"]) ** 2) ** 0.5
        esperado = ref["abajo"] * math.tan(math.radians(inc))
        if inc >= 4 and sin < 0.5 * esperado:
            print(f"  AVISO {nom}: la Pixhawk se inclino {inc:.0f} grados pero el pad en la camara solo se movio "
                  f"{sin:.0f} cm (esperado ~{esperado:.0f} cm). La camara NO se inclino con la Pixhawk: "
                  "inclina TODO el dron o revisa que la Pixhawk este fija al marco.")
    peor = max(((x["niv_adelante"] - ref["niv_adelante"]) ** 2 + (x["niv_derecha"] - ref["niv_derecha"]) ** 2) ** 0.5
               for x in p[1:])
    inc = max(max(abs(x["roll"] - ref["roll"]), abs(x["pitch"] - ref["pitch"])) for x in (p[1], p[3]))
    if inc < 4:
        print("  C2: inclina mas el dron (al menos ~8 grados) y repite.")
    elif peor < 4:
        print("  C2: PASA. La compensacion de inclinacion funciona (nivelado se mueve < 4 cm).")
    else:
        print(f"  C2: FALLA. 'nivelado' se movio {peor:.1f} cm (debe ser < 4 cm).")


if __name__ == "__main__":
    modo, args = sys.argv[1], sys.argv[2:]
    {"pos": lambda: pos(*args), "b2": lambda: b2(*args), "b3": lambda: b3(*args), "c2": lambda: c2(*args)}[modo]()
