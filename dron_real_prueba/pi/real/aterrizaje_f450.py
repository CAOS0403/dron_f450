#!/usr/bin/env python3
"""
Lanzador del control de la simulacion (aterrizaje_pd_ff.py) en el F450 con la configuracion
actual (19 nov 2026). Es una capa delgada sobre real/aterrizaje_real.py, que NO se modifica:

  - usa real/config_f450.json (config_dron.json + ID 2 medido + layout del anillo),
  - --anillo: cambia el detector por real/detector_anillo.py (IDs 1, 2 y anillo 10-17).
    Sin --anillo el detector es exactamente el de la simulacion (IDs 1 y 2).

Todo lo demas (opciones, seguridad, logs en logs_real/) es el de aterrizaje_real.py:
  python3 real/aterrizaje_f450.py                      # observar (no manda nada)
  python3 real/aterrizaje_f450.py --anillo             # observar con el anillo
  python3 real/aterrizaje_f450.py --volar [--anillo] --etiqueta "osc 0.126"
Normalmente se lanza con ~/dron_real/dron_real.sh (para el video y los otros scripts de control).
"""
import argparse
import atexit
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "scripts"))


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default=os.path.join(AQUI, "config_f450.json"))
    pre.add_argument("--anillo", action="store_true",
                     help="usar tambien el anillo de IDs 10-17 (real/detector_anillo.py)")
    pre.add_argument("--layout", default=None, help="layout del pad (por defecto el de la config)")
    propios, resto = pre.parse_known_args()

    import aterrizaje_pd_ff as apf
    import aterrizaje_real
    from entradas_pi import cargar_config

    if propios.anillo:
        from detector_anillo import DetectorAnillo
        cfg = cargar_config(propios.config)
        ruta = propios.layout or cfg["pad"].get("anillo_layout")
        if not ruta:
            raise SystemExit("--anillo: falta pad.anillo_layout en la config (o --layout).")
        ruta = ruta if os.path.isabs(ruta) else os.path.join(AQUI, ruta)
        if not os.path.exists(ruta):
            raise SystemExit(f"--anillo: no existe el layout {ruta}")
        creados = []

        def fabrica(*args, **kw):
            d = DetectorAnillo(*args, layout_ruta=ruta, **kw)
            creados.append(d)
            return d

        apf.DetectorPad = fabrica           # Aterrizaje.__init__ lo crea con este nombre

        def estadistica():
            for d in creados:
                sys.__stdout__.write(f"Detector con anillo ({os.path.basename(ruta)}): pose combinada en "
                                     f"{d.n_combinada} cuadros, descartada en {d.n_rechazada}\n")
        atexit.register(estadistica)
        print(f"DETECTOR: IDs 1, 2 y anillo 10-17 con {ruta}")
    else:
        print("DETECTOR: el de la simulacion (IDs 1 y 2; el anillo se ignora)")

    sys.argv = [os.path.join(AQUI, "aterrizaje_real.py"), "--config", propios.config] + resto
    aterrizaje_real.main()


if __name__ == "__main__":
    main()
