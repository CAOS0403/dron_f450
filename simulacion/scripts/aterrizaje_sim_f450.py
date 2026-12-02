#!/usr/bin/env python3
"""Lanzador de Gazebo equivalente a real/aterrizaje_f450.py del dron (campana B5, 25 nov 2026).

Corre el MISMO control que vuela el F450: aterrizaje_pd_ff.py + la capa
aterrizaje_tiempo_real.py (activa con --tiempo-real / --sync-modo tiempo_real) + el detector con
anillo real/detector_anillo.py con el layout medido (real/pad_layout_20261119.json), igual que
aterrizaje_f450.py en la Pi. Lo unico propio de la simulacion son los modelos de realismo
(scripts/realismo_b5.py), que solo actuan con las banderas --*-f450 de siempre.

Opciones propias (el resto pasa a aterrizaje_pd_ff.py):
  --sin-anillo         detector de la simulacion (IDs 1 y 2), como dron_real.sh volar-sin-anillo
  --realismo b5|b4     modelos de realismo recalibrados con los vuelos (b5, por defecto) o los de B4
  --semilla N          semilla de los modelos de realismo (corridas pareadas)
  --retardo-vz-extra S retardo del empuje adicional al de --realismo b5 [s] (default 0; campana B6)
Uso (Gazebo y SITL corriendo):
  /usr/bin/python3 scripts/aterrizaje_sim_f450.py --modelo f450 --salida actitud --fuente-z vz \
      --ruido-f450 --retraso-f450 --perdida-f450 --perturbacion-f450 --sync --tiempo-real --semilla 3
"""
import argparse
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(RAIZ, "real"))
LAYOUT = os.path.join(RAIZ, "real", "pad_layout_20261119.json")


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--sin-anillo", action="store_true")
    pre.add_argument("--realismo", choices=("b5", "b4"), default="b5")
    pre.add_argument("--semilla", type=int, default=None)
    pre.add_argument("--retardo-vz-extra", type=float, default=0.0,
                     help="s de retardo del empuje ademas del de --realismo b5 (cola en enviar_actitud; B6)")
    pre.add_argument("--pert-sd", type=float, default=None, help="solo calibracion: sd de la perturbacion B5")
    pre.add_argument("--pert-tau", type=float, default=None, help="solo calibracion: correlacion [s]")
    propios, resto = pre.parse_known_args()

    import aterrizaje_pd_ff as apf
    import aterrizaje_tiempo_real
    import realismo_b5
    if propios.pert_sd is not None:
        realismo_b5.PERTURBACION["sd"] = propios.pert_sd
    if propios.pert_tau is not None:
        realismo_b5.PERTURBACION["tau"] = propios.pert_tau
    aterrizaje_tiempo_real.instalar(apf)
    extra = realismo_b5.instalar(apf, semilla=propios.semilla, nivel=propios.realismo,
                                 retardo_extra=propios.retardo_vz_extra)

    if not propios.sin_anillo:
        from detector_anillo import DetectorAnillo, cargar_layout

        def fabrica(*args, **kw):
            return DetectorAnillo(*args, layout_ruta=LAYOUT, **kw)
        apf.DetectorPad = fabrica
    if propios.realismo == "b5":
        apf.DetectorPad = realismo_b5.envolver_detector(
            apf.DetectorPad, None if propios.semilla is None else propios.semilla + 5)
        # centro del ID 2 en la textura de Gazebo = el del layout (en el dron: config_f450.json)
        cc = [float(x) for x in cargar_layout(LAYOUT)[2][:, :2].mean(axis=0)]
    txt_det = ("DETECTOR: IDs 1, 2 y anillo 10-17 con " + LAYOUT) if not propios.sin_anillo else \
        "DETECTOR: IDs 1 y 2 (--sin-anillo)"

    argumentos = apf.argumentos

    def argumentos_sim(argv=None):
        a = argumentos(argv)
        if a.perdida_f450:
            a.perdida_det, a.rafaga_det = extra["perdida"]["frac"], extra["perdida"]["rafaga"]
        a.semilla_perdida = extra["semilla_perdida"]
        if not propios.sin_anillo:
            a.centro_chico = cc          # como real/aterrizaje_real.py con config_f450.json
        sufijo = ("+anillo" if not propios.sin_anillo else "sin-anillo") + f" realismo-{propios.realismo}"
        if propios.semilla is not None:
            sufijo += f" semilla-{propios.semilla}"
        if propios.retardo_vz_extra > 0:
            sufijo += f" vzextra-{propios.retardo_vz_extra:g}"
        a.etiqueta = f"{a.etiqueta} {sufijo}".strip()
        return a
    apf.argumentos = argumentos_sim
    print(txt_det)
    print(realismo_b5.texto(propios.realismo) + (f" Semilla {propios.semilla}." if propios.semilla is not None else "")
          + (f" Retardo vertical adicional (--retardo-vz-extra) {propios.retardo_vz_extra} s."
             if propios.retardo_vz_extra > 0 else ""))
    sys.argv = [os.path.join(AQUI, "aterrizaje_pd_ff.py")] + resto
    apf.main()


if __name__ == "__main__":
    main()
