#!/usr/bin/env python3
"""
Prueba en banco del dron real, SIN motores: camara, deteccion del pad, latencia y,
opcionalmente, el enlace con el Pixhawk. Es el paso 1 de LEEME_REAL.md.

Mide durante --segundos:
  - cuadros por segundo de la camara y detecciones por segundo (criterio >= 25 Hz),
  - tiempo de deteccion + solvePnP por cuadro,
  - latencia de la camara (llegada - exposicion, con el timestamp del sensor),
  - posicion del punto de aterrizaje en el marco del dron (adelante, derecha, abajo).
Con --mav ademas: actitud del Pixhawk, la fuente de altura que se usaria sin GPS
(la de config_dron.json: 'vz'), GUID_OPTIONS, WP_SPD_UP/DN, FS_GCS_ENABLE, la
posicion del pad en el marco nivelado (como la usa el control), las tasas reales
de la telemetria (deben ser >= 20 Hz) y la deriva del barometro contra la integral
de la vz con el dron quieto.

Comprobaciones a mano mientras corre:
  1. Pad debajo de la camara, quieto: la distancia 'abajo' debe coincidir con la cinta.
  2. Mover el pad hacia la NARIZ del dron: 'adelante' debe crecer. Hacia la derecha:
     'derecha' debe crecer. Si no, corregir "arriba_imagen" en config_dron.json.
  3. Con --mav, inclinar el dron unos grados con el pad quieto: la posicion nivelada
     casi no debe cambiar (compensacion de inclinacion).

Uso:
  python3 real/prueba_camara.py
  python3 real/prueba_camara.py --mav udpin:127.0.0.1:14551 --segundos 30
  python3 real/prueba_camara.py --guardar 5        # guarda 5 cuadros en logs_real/
"""
import argparse
import os
import sys
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

import aterrizaje_pd_ff as apf                                             # noqa: E402
from entradas_pi import EntradasPi, cargar_calibracion, cargar_config, geometria  # noqa: E402
from vision_pad import DetectorPad                                         # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(AQUI, "config_dron.json"))
    ap.add_argument("--segundos", type=float, default=20.0)
    ap.add_argument("--mav", default=None, help="URL MAVLink del Pixhawk (opcional)")
    ap.add_argument("--guardar", type=int, default=0, help="cuadros a guardar como PNG")
    args = ap.parse_args()

    cfg = cargar_config(args.config)
    K, dist = cargar_calibracion(cfg["camara"])
    R_cam, t_cam, alt_patas = geometria(cfg)
    pad = cfg["pad"]
    det = DetectorPad(pad["lado_grande_m"], pad["lado_chico_m"], K_=K, dist=dist,
                      centro_chico=pad.get("centro_chico_m"), preferir=pad.get("preferir", "grande"))
    print(f"Calibracion: fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}, "
          f"dist {np.round(dist, 4).tolist()}")
    ent = EntradasPi(cfg["camara"])

    veh = None
    if args.mav:
        veh = apf.Vehiculo(args.mav, ent.t_sim, baud=cfg["mavlink"].get("baud", 921600),
                           fuente_z=cfg["mavlink"].get("fuente_z", "auto"))
        fuente = veh.elegir_fuente()
        print(f"Fuente de altura del dron: {fuente}")
        for p in ("GUID_OPTIONS", "WP_SPD_UP", "WP_SPD_DN", "WPNAV_SPEED_UP", "WPNAV_SPEED_DN",
                  "FS_GCS_ENABLE", "GUID_TIMEOUT"):
            print(f"  {p:16s} = {veh.leer_param(p, timeout=1.0)}")

    os.makedirs(os.path.join(RAIZ, "logs_real"), exist_ok=True)
    visto, n_img, n_det, t_proc = 0, 0, {1: 0, 2: 0}, []
    guardados = 0
    t0 = time.monotonic()
    t_rep = t0
    while time.monotonic() - t0 < args.segundos:
        n, t_img, gris = ent.ultima_imagen()
        if n == visto or gris is None:
            time.sleep(0.001)
            continue
        visto = n
        n_img += 1
        a = time.monotonic()
        dets = det.detectar(gris)
        t_proc.append(time.monotonic() - a)
        if guardados < args.guardar and n_img % 15 == 0:
            import cv2
            ruta = os.path.join(RAIZ, "logs_real", f"cuadro_{guardados}.png")
            cv2.imwrite(ruta, gris)
            guardados += 1
            print("Guardado", ruta)
        if not dets:
            continue
        d = dets[0]
        n_det[d["id"]] = n_det.get(d["id"], 0) + 1
        if time.monotonic() - t_rep >= 0.5:
            t_rep = time.monotonic()
            frd = R_cam @ d["punto_cv"] + t_cam
            txt = (f"ID {d['id']} ({d['lado_px']:.0f} px): adelante {frd[0] * 100:+6.1f} cm  "
                   f"derecha {frd[1] * 100:+6.1f} cm  abajo {frd[2] * 100:6.1f} cm  "
                   f"(patas a {(frd[2] - alt_patas) * 100:5.1f} cm del pad)")
            if veh is not None:
                tb = veh.sync.a_boot(t_img)
                att = veh.att.en(tb) if tb is not None else None
                if att is not None:
                    lvl = apf.R_ned_frd(att[0], att[1], 0.0) @ frd
                    txt += (f" | roll {np.degrees(att[0]):+5.1f} pitch {np.degrees(att[1]):+5.1f}"
                            f" -> nivelado adelante {lvl[0] * 100:+6.1f} derecha {lvl[1] * 100:+6.1f}")
            print(txt)

    dur = time.monotonic() - t0
    med, p95 = ent.latencia()
    tp = np.array(t_proc) * 1000 if t_proc else np.array([np.nan])
    tasa = sum(n_det.values()) / dur
    print("\n============ RESUMEN DE LA PRUEBA ============")
    print(f"Camara:      {n_img / dur:5.1f} cuadros/s procesados")
    print(f"Detecciones: {tasa:5.1f} Hz  (ID1 {n_det.get(1, 0)}, ID2 {n_det.get(2, 0)})  "
          f"[{'OK' if tasa >= 25 else 'NO'} >= 25 Hz]")
    print(f"Deteccion + PnP: mediana {np.median(tp):.1f} ms, p95 {np.percentile(tp, 95):.1f} ms")
    print(f"Latencia camara: mediana {med * 1000:.1f} ms, p95 {p95 * 1000:.1f} ms "
          "(el filtro la compensa; anotarla)")
    ent.cerrar()
    if veh is not None:
        # tasas reales y comparacion barometro vs integral de vz (dron quieto: lo ideal es 0)
        print(f"Telemetria: GLOBAL_POSITION_INT {veh.tasa('global'):.0f} Hz, ATTITUDE "
              f"{veh.tasa('att'):.0f} Hz [{'OK' if veh.tasa('global') >= 20 else 'NO'} >= 20 Hz]")
        for f in ("global", "vz"):
            with veh.hist[f].lock:
                d = list(veh.hist[f].d)          # las ultimas 400 muestras
            if len(d) > 2:
                z = np.array([-x[2] for _, x in d])
                print(f"Altura '{f}' (ultimos {d[-1][0] - d[0][0]:.0f} s, quieto): sd "
                      f"{z.std() * 100:.1f} cm, pico a pico {np.ptp(z) * 100:.1f} cm")
        veh.cerrar()


if __name__ == "__main__":
    main()
