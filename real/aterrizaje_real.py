#!/usr/bin/env python3
"""
Aterrizaje en el dron real (Raspberry Pi 5 + Pixhawk, ArduCopter en GUIDED_NOGPS).

Es el mismo aterrizaje_pd_ff.py de la simulacion (estimador, PD + feedforward,
fases, sincronia del contacto, limite de acercamiento) con:
  - la camara de la Pi en vez de Gazebo (entradas_pi.py),
  - la calibracion, la geometria y el pad de config_dron.json,
  - salida 'actitud': SET_ATTITUDE_TARGET (cabeceo/alabeo + tasa de ascenso),
    control X-Y relativo al pad (sin GPS no hay posicion del dron).

Seguridad, igual que el control de Carlos:
  - SIN --volar no manda nada al Pixhawk: solo vision + estimador + log.
  - NUNCA arma. Manda comandos solo mientras el piloto tiene GUIDED_NOGPS desde el
    radio; si el piloto cambia de modo, el intento se cancela en el acto.
  - Flujo (9 nov 2026): el piloto vuela a mano (ALT_HOLD / STABILIZE) hasta tener el
    pad bajo el dron y pone GUIDED_NOGPS con el radio: empieza la secuencia autonoma
    (seguir la plataforma y aterrizar). Si no ve el pad en 1.5 s, o lo pierde 0.5 s
    fuera del compromiso, se queda quieto (nivelado con el trim aprendido, sin subir ni
    bajar; por debajo de 0.5 m primero sube) y DEVUELVE EL CONTROL AL PILOTO poniendo
    ALT_HOLD (--modo-piloto). Es el unico cambio de modo que hace. Despues espera el
    siguiente intento: el piloto saca el switch de GUIDED_NOGPS y lo vuelve a poner.
    Ctrl+C termina el script.
  - Al contacto NO desarma (--al-tocar piloto): deja el dron nivelado y bajando
    hasta que el piloto lo desarme.
  - Limite de acercamiento siempre activo.

Uso:
  python3 real/aterrizaje_real.py --freq 0                 # observar, plataforma quieta
  python3 real/aterrizaje_real.py --freq 0.2 --volar       # volar, plataforma a 0.2 Hz
  python3 real/aterrizaje_real.py --freq 0.2 --volar --etiqueta "real 0.2 Hz"
Cualquier otra opcion de aterrizaje_pd_ff.py se puede agregar (p. ej. --wn-xy 1.0).
"""
import argparse
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

import aterrizaje_pd_ff as apf                                             # noqa: E402
from entradas_pi import EntradasPi, cargar_calibracion, cargar_config, geometria  # noqa: E402


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default=os.path.join(AQUI, "config_dron.json"))
    pre.add_argument("--volar", action="store_true",
                     help="mandar comandos al Pixhawk (sin esto solo observa)")
    pre.add_argument("-h", "--help", action="store_true")
    propios, resto = pre.parse_known_args()
    if propios.help:
        print(__doc__)
        apf.argumentos(["--help"])
        return

    cfg = cargar_config(propios.config)
    base = ["--salida", "actitud", "--sync",
            "--mav", cfg["mavlink"]["url"], "--baud", str(cfg["mavlink"].get("baud", 921600)),
            "--lado-grande", str(cfg["pad"]["lado_grande_m"]),
            "--lado-chico", str(cfg["pad"]["lado_chico_m"]),
            "--preferir", cfg["pad"].get("preferir", "grande"),
            "--fuente-z", cfg["mavlink"].get("fuente_z", "auto"),
            "--logdir", os.path.join(RAIZ, "logs_real")]
    if cfg["mavlink"].get("tasa_min_hz"):
        base += ["--tasa-min", str(cfg["mavlink"]["tasa_min_hz"])]
    a = apf.argumentos(base + resto)

    # --- comprobaciones que el script de simulacion no necesita ---
    if a.salida != "actitud":
        raise SystemExit("En el dron real la salida es 'actitud' (GUIDED_NOGPS, sin GPS).")
    if a.estimador == "armonico" and "--freq" not in resto:
        raise SystemExit("Indica --freq (la frecuencia que programaron en el Arduino de la plataforma; "
                         "0 = quieta) o usa --estimador ca.")
    if a.ruido_f450 or a.retraso_f450 or a.perdida_det > 0 or a.perturbacion_f450 or a.modelo != "iris":
        raise SystemExit("--ruido-f450, --retraso-f450, --perdida-det/--perdida-f450, --perturbacion-f450 y --modelo "
                         "son solo "
                         "para la simulacion.")
    if a.sin_monitor and propios.volar:
        raise SystemExit("--sin-monitor no se permite con --volar: el monitor de altura detecta "
                         "el fallo del EKF por vibracion del 10 nov.")
    if propios.volar and a.sin_limite:
        raise SystemExit("--sin-limite no se permite con --volar.")
    a.solo_observar = a.solo_observar or not propios.volar

    K, dist = cargar_calibracion(cfg["camara"])
    a.K, a.dist = K, dist
    a.centro_chico = cfg["pad"].get("centro_chico_m")
    a.R_cam, a.t_cam, a.alt_patas = geometria(cfg)

    print("=" * 66)
    print("MODO:", "VOLAR (manda comandos en GUIDED_NOGPS)" if not a.solo_observar else
          "OBSERVAR (no manda nada al Pixhawk)")
    print(f"Camara {cfg['camara']['ancho']}x{cfg['camara']['alto']}, fx {K[0, 0]:.1f}, "
          f"cx {K[0, 2]:.1f}, cy {K[1, 2]:.1f}; pad ID1 {a.lado_grande * 100:.0f} cm, "
          f"ID2 {a.lado_chico * 100:.0f} cm")
    if not a.solo_observar:
        print("Antes de seguir: helices revisadas, jaula cerrada, piloto con el radio y el switch")
        print("de modo a la mano. El script no arma. Solo cambia de modo para devolver el control")
        print(f"({a.modo_piloto}) si pierde el pad: palanca de aceleracion AL CENTRO al activar.")
    print("=" * 66)

    ent = EntradasPi(cfg["camara"])
    veh = apf.Vehiculo(a.mav, ent.t_sim, baud=a.baud, fuente_z=a.fuente_z)
    try:
        apf.Aterrizaje(a, ent, veh).correr()
    finally:
        med, p95 = ent.latencia()
        print(f"Latencia de la camara (llegada - exposicion): mediana {med * 1000:.0f} ms, "
              f"p95 {p95 * 1000:.0f} ms")
        veh.cerrar()
        ent.cerrar()


if __name__ == "__main__":
    main()
