#!/usr/bin/env python3
"""
Mide el ruido y la deriva de la altura que publica el autopiloto, con el dron QUIETO
en el piso (desarmado). Sirve para comparar SITL con el F450 real:

  F450 real (Carlos, 3 nov 2026, 60 s quieto):
    relative_alt (barometro)  sd 12 cm, pico a pico 65 cm
    vz del EKF                sd 1.2 cm/s

Compara tres alturas:
  global -> GLOBAL_POSITION_INT.relative_alt (la del barometro sin GPS)
  vz     -> integral de GLOBAL_POSITION_INT.vz (la que usa el script con --fuente-z vz)
  local  -> LOCAL_POSITION_NED (si existe; en SITL con GPS)

Ojo: con el dron en el aire en GUIDED, el autopiloto mantiene constante su propia
altura estimada, asi que el error del barometro se ve como movimiento real del dron y
no en relative_alt. Por eso la medicion se hace en el piso.

Uso:
  /usr/bin/python3 tools/medir_altura.py                              # SITL (tcp:127.0.0.1:5762)
  /usr/bin/python3 tools/medir_altura.py --ruido-f450                 # SITL + ruido del F450
  /usr/bin/python3 tools/medir_altura.py --mav udpin:127.0.0.1:14552  # F450 por MAVProxy
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "scripts"))
import aterrizaje_pd_ff as apf   # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mav", default="tcp:127.0.0.1:5762")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--segundos", type=float, default=60.0)
    ap.add_argument("--ruido-f450", action="store_true",
                    help="agregar el ruido del F450 que usa aterrizaje_pd_ff.py --ruido-f450 "
                         "(para comprobar que se parece al real)")
    args = ap.parse_args()

    veh = apf.Vehiculo(args.mav, time.monotonic, baud=args.baud, fuente_z="vz",
                       ruido=apf.RuidoAltura() if args.ruido_f450 else None)
    if veh.armado:
        print("AVISO: el dron esta armado. La medicion es valida solo con el dron quieto en el piso.")
    for p in ("SIM_BARO_RND", "SIM_BARO_DRIFT", "EK3_SRC1_VELZ", "EK3_SRC1_POSZ"):
        v = veh.leer_param(p, timeout=1.0)
        if v is not None:
            print(f"  {p:15s} = {v:g}")
    print(f"Midiendo {args.segundos:.0f} s ...")
    datos = {f: [] for f in ("global", "vz", "local")}
    ult = {f: None for f in datos}
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.segundos:
        for f in datos:
            tb, x = veh.hist[f].ultimo()
            if tb is not None and tb != ult[f]:
                ult[f] = tb
                datos[f].append((tb, -x[2], -x[5]))
        time.sleep(0.005)
    # tasa con el reloj del autopiloto (en SITL, tiempo simulado: no depende del RTF)
    hz = {f: (len(d) - 1) / (d[-1][0] - d[0][0]) if len(d) > 1 and d[-1][0] > d[0][0] else 0.0
          for f, d in datos.items()}
    print(f"\nTasas (reloj del autopiloto): GLOBAL_POSITION_INT {hz['global']:.0f} Hz, "
          f"LOCAL_POSITION_NED {hz['local']:.0f} Hz")
    print(f"{'altura':8s} {'muestras':>8s} {'sd [cm]':>8s} {'p-p [cm]':>9s} "
          f"{'deriva [cm/min]':>16s} {'sd vz [cm/s]':>13s}")
    for f, d in datos.items():
        if len(d) < 10:
            print(f"{f:8s} {len(d):8d}   (no llega)")
            continue
        a = np.array(d)
        t, z, vz = a[:, 0] - a[0, 0], a[:, 1], a[:, 2]
        pend = np.polyfit(t, z, 1)[0] if np.ptp(t) > 1 else float("nan")
        print(f"{f:8s} {len(a):8d} {z.std() * 100:8.1f} {np.ptp(z) * 100:9.1f} "
              f"{pend * 6000:16.1f} {vz.std() * 100:13.2f}")
    print("\nF450 real: relative_alt sd 12 cm y 65 cm p-p; vz sd 1.2 cm/s.")
    veh.cerrar()


if __name__ == "__main__":
    main()
