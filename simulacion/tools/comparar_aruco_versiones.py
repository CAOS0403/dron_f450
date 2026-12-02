#!/usr/bin/env python3
"""Compara la deteccion del pad (vision_pad.DetectorPad) entre versiones de OpenCV.

La Raspberry Pi puede terminar con otra version de OpenCV que la simulacion (5.0.0):
con Raspberry Pi OS Bookworm, picamera2 de apt obliga a numpy 1.x y OpenCV 5 exige
numpy >= 2 (paquete_pi/README.md). La API de ArUco cambio en 4.7 (ArucoDetector) y el
detector se reescribio; aqui se mide si eso cambia lo que ve el control.

Tres pasos (el primero con la version de la simulacion; el segundo, en cada entorno):
  1. generar:  imagenes de la camara del F450 (la del modelo de Gazebo convertida con la
               calibracion real, como en tools/prueba_offline.py) sobre el pad anidado,
               de 0.07 a 2.0 m de lente a pad, centrado y desplazado, nivelado e inclinado.
  2. detectar: corre DetectorPad con la calibracion real sobre esas imagenes y guarda,
               por imagen, el marcador usado, su lado en px y el punto de aterrizaje.
  3. comparar: tabla por altura: tasa de deteccion por ID y diferencia del punto contra
               la referencia (la primera version dada) y contra la verdad.

  /usr/bin/python3 tools/comparar_aruco_versiones.py generar imgs.npz
  <python del entorno> tools/comparar_aruco_versiones.py detectar imgs.npz cv5.json
  /usr/bin/python3 tools/comparar_aruco_versiones.py comparar cv5.json cv410.json cv46.json
El paso 2 solo necesita numpy y cv2 (no Gazebo ni la prueba offline).
"""
import json
import math
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

ALTURAS = (0.07, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.60, 0.80, 1.00, 1.20, 1.50, 2.00)
DESPLAZ = ((0.0, 0.0), (0.03, 0.02), (-0.05, 0.04), (0.10, -0.08))   # pad - dron (N, E) [m]
INCLIN = ((0.0, 0.0), (4.0, -3.0), (-8.0, 6.0))                     # roll, pitch [grados]


def generar(ruta):
    sys.path.insert(0, os.path.join(RAIZ, "tools"))
    import cv2
    import oscilar_plataforma as osc
    import prueba_offline as po
    import aterrizaje_pd_ff as apf
    m = po.Mundo(osc.parser().parse_args(["--amp", "0"]), modelo="f450", semilla=1)
    imgs, meta = [], []
    for h in ALTURAS:
        for dn, de in DESPLAZ:
            for rd, pd in INCLIN:
                att = (math.radians(rd), math.radians(pd), 0.0)
                d_sup = -(po.Z_PLAT + m.z_plat(10.0))
                # lente a h del pad: base_link = lente - R [0, 0, cam_bajo]
                lente = np.array([-dn, -de, d_sup - h])
                r = lente - apf.R_ned_frd(*att) @ np.array([0.0, 0.0, m.cam_bajo])
                imgs.append(m.render(10.0, r, att))
                # verdad: centro del pad en el marco de la camara (OpenCV)
                R_wc = apf.R_ned_frd(*att) @ m.R_cam
                p_cv = R_wc.T @ (np.array([0.0, 0.0, d_sup]) - lente)
                meta.append([h, dn, de, rd, pd, *p_cv])
    np.savez_compressed(ruta, imgs=np.array(imgs), meta=np.array(meta),
                        cv_genero=cv2.__version__)
    print(f"{len(imgs)} imagenes {imgs[0].shape[1]}x{imgs[0].shape[0]} -> {ruta}")


def detectar(ruta, salida):
    import cv2
    from vision_pad import DetectorPad, cargar_calib_f450
    K, dist, _ = cargar_calib_f450()
    det = DetectorPad(0.18, 0.02, K, dist, preferir="grande")
    d = np.load(ruta)
    imgs = d["imgs"]
    res = []
    for g in imgs[:5]:                      # calentamiento
        det.detectar(g)
    t0 = time.perf_counter()
    for g in imgs:
        lista = det.detectar(g)
        ids = sorted({x["id"] for x in lista})
        if lista:
            x = lista[0]
            res.append(dict(ids=ids, id=x["id"], lado_px=x["lado_px"], p=x["punto_cv"].tolist()))
        else:
            res.append(dict(ids=[], id=None))
    ms = (time.perf_counter() - t0) / len(imgs) * 1000
    api = "ArucoDetector (>= 4.7)" if hasattr(cv2.aruco, "ArucoDetector") else \
        "detectMarkers + DetectorParameters_create (< 4.7)"
    json.dump(dict(cv=cv2.__version__, numpy=np.__version__, api=api, ms_por_cuadro=ms,
                   reducida=det.n_reducida, res=res, meta=d["meta"].tolist()),
              open(salida, "w"))
    print(f"OpenCV {cv2.__version__} ({api}), numpy {np.__version__}: {len(imgs)} imagenes, "
          f"{ms:.1f} ms por cuadro -> {salida}")


def comparar(rutas):
    datos = [json.load(open(r)) for r in rutas]
    ref = datos[0]
    meta = np.array(ref["meta"])
    print("Versiones:")
    for d, r in zip(datos, rutas):
        print(f"  {os.path.basename(r)}: OpenCV {d['cv']} [{d['api']}], numpy {d['numpy']}, "
              f"{d['ms_por_cuadro']:.1f} ms por cuadro (PC), ID 1 por imagen reducida {d['reducida']}")
    cab = "lente-pad [m] | " + " | ".join(f"{d['cv']}: ID1/ID2/nada  err [mm]  dif ref [mm]"
                                          for d in datos)
    print("\nPor altura (n imagenes por fila = %d). err = |punto - verdad| mediana; dif ref = "
          "|punto - punto de %s| maxima con el mismo ID" % (len(DESPLAZ) * len(INCLIN), ref["cv"]))
    print(cab)
    total = {i: dict(dif=[], mismo=0, n=0, cambio=0) for i in range(len(datos))}
    for h in ALTURAS:
        sel = np.where(np.isclose(meta[:, 0], h))[0]
        cols = []
        for i, d in enumerate(datos):
            n1 = sum(1 for k in sel if d["res"][k]["id"] == 1)
            n2 = sum(1 for k in sel if d["res"][k]["id"] == 2)
            n0 = len(sel) - n1 - n2
            err, dif = [], []
            for k in sel:
                x, xr = d["res"][k], ref["res"][k]
                if x["id"] is None:
                    continue
                err.append(np.linalg.norm(np.array(x["p"]) - meta[k, 5:8]) * 1000)
                total[i]["n"] += 1
                if xr["id"] == x["id"]:
                    dif.append(np.linalg.norm(np.array(x["p"]) - np.array(xr["p"])) * 1000)
                    total[i]["mismo"] += 1
                elif xr["id"] is not None:
                    total[i]["cambio"] += 1
            total[i]["dif"] += dif
            cols.append(f"{n1:2d}/{n2:2d}/{n0:2d}  {np.median(err) if err else math.nan:6.1f}  "
                        f"{max(dif) if dif else math.nan:6.2f}")
        print(f"{h:13.2f} | " + " | ".join(cols))
    print("\nResumen contra la referencia:")
    for i, d in enumerate(datos[1:], 1):
        t = total[i]
        nd = sum(1 for x in d["res"] if x["id"] is not None)
        nr = sum(1 for x in ref["res"] if x["id"] is not None)
        print(f"  {d['cv']}: detecta {nd}/{len(d['res'])} (referencia {nr}); usa otro ID en "
              f"{t['cambio']} imagenes; con el mismo ID la diferencia del punto es mediana "
              f"{np.median(t['dif']) if t['dif'] else math.nan:.3f} mm, maxima "
              f"{max(t['dif']) if t['dif'] else math.nan:.2f} mm")


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("generar", "detectar", "comparar"):
        print(__doc__)
        sys.exit(1)
    if sys.argv[1] == "generar":
        generar(sys.argv[2])
    elif sys.argv[1] == "detectar":
        detectar(sys.argv[2], sys.argv[3])
    else:
        comparar(sys.argv[2:])
