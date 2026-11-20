#!/usr/bin/env python3
"""
Mueve la plataforma oscilatoria en Gazebo siguiendo el RELOJ DE SIMULACION.

Perfiles (--perfil):
  seno      z = A sin(2 pi f t)                                   (por defecto)
  suma      z = A sin(2 pi f t) + A2 sin(2 pi f2 t + 1 rad)
            dos frecuencias no armonicas: el movimiento no se repite igual
  cambio    seno cuya frecuencia salta entre f y f2 cada --t-cambio s
            (la fase es continua: no hay saltos de posicion)
  barrido   seno cuya frecuencia varia suavemente entre f y f2 con periodo
            --t-mod s (la frecuencia cambia durante todo el aterrizaje)
  aleatorio suma de --n-comp senos con frecuencias y fases al azar entre f y
            f2 (semilla --semilla), escalada a la amplitud A: movimiento
            irregular, sin periodo

En todos: z(t) = offset + r(t) * perfil(t), con r(t) una rampa de entrada (por
defecto 3 s) para no arrancar con un escalon de velocidad.

- t es el tiempo simulado desde que arranca el script, no el reloj de la PC.
  En la VM Gazebo corre a ~30-60 % de tiempo real; si se usara el reloj de la
  PC la plataforma oscilaria 2-3 veces mas rapido de lo especificado.
- La consigna se publica en /plataforma/cmd_z (gz.msgs.Double) en cada paso
  del reloj de simulacion (1 kHz simulado); la junta la sigue con exactitud.

Ejemplos:
  python3 oscilar_plataforma.py                    # 0.3 Hz, +-0.125 m
  python3 oscilar_plataforma.py --freq 0.5
  python3 oscilar_plataforma.py --amp 0.10 --freq 0.2
  python3 oscilar_plataforma.py --perfil suma --amp 0.08 --freq 0.2 --amp2 0.05 --freq2 0.45
  python3 oscilar_plataforma.py --perfil cambio --freq 0.2 --freq2 0.4 --t-cambio 20
  python3 oscilar_plataforma.py --perfil barrido --freq 0.15 --freq2 0.45 --t-mod 40
  python3 oscilar_plataforma.py --perfil aleatorio --freq 0.1 --freq2 0.5 --semilla 3
  python3 oscilar_plataforma.py --amp 0                 # plataforma quieta
Ctrl+C la detiene (la plataforma se queda en la ultima posicion).

Vigilancia: tambien lee /plataforma/joint_state y avisa si la junta no sigue
la consigna (por ejemplo, si quedo atorada en un tope).
"""
import argparse
import math
import threading
import time

LIMITE = 0.15  # carrera util de la junta prismatica [m] (topes de la junta a +-0.25)

PERFILES = ("seno", "suma", "cambio", "barrido", "aleatorio")


def crear_perfil(args):
    """Devuelve z(t) [m] (sin offset ni rampa) para los argumentos dados.
    No depende de Gazebo: tools/prueba_offline.py usa la misma funcion."""
    A, f, f2 = args.amp, args.freq, args.freq2
    w = 2.0 * math.pi * f

    if args.perfil == "seno":
        return lambda t: A * math.sin(w * t)

    if args.perfil == "suma":
        w2, A2 = 2.0 * math.pi * f2, args.amp2
        return lambda t: A * math.sin(w * t) + A2 * math.sin(w2 * t + 1.0)

    if args.perfil == "cambio":
        # fase continua: integral de 2 pi f(t); f alterna f, f2, f, ... cada Tc s
        Tc = args.t_cambio

        def z(t):
            n = int(t // Tc)
            ciclos = (n + 1) // 2 * f * Tc + n // 2 * f2 * Tc     # fases completas previas
            f_act = f if n % 2 == 0 else f2
            fase = 2.0 * math.pi * (ciclos + f_act * (t - n * Tc))
            return A * math.sin(fase)
        return z

    if args.perfil == "barrido":
        # f(t) = fm + df sin(2 pi t / Tm)  ->  fase = 2 pi [fm t + df Tm/(2 pi) (1 - cos(2 pi t/Tm))]
        fm, df, Tm = 0.5 * (f + f2), 0.5 * (f2 - f), args.t_mod

        def z(t):
            fase = 2.0 * math.pi * (fm * t + df * Tm / (2.0 * math.pi) *
                                    (1.0 - math.cos(2.0 * math.pi * t / Tm)))
            return A * math.sin(fase)
        return z

    if args.perfil == "aleatorio":
        import random
        rnd = random.Random(args.semilla)
        comps = []
        for _ in range(args.n_comp):
            fi = rnd.uniform(min(f, f2), max(f, f2))
            comps.append((2.0 * math.pi * fi, rnd.uniform(0, 2 * math.pi), rnd.uniform(0.5, 1.0)))
        # escala para que el maximo en los primeros 600 s sea A
        crudo = lambda t: sum(a * math.sin(wi * t + ph) for wi, ph, a in comps)  # noqa: E731
        pico = max(abs(crudo(0.05 * k)) for k in range(12000)) or 1.0
        return lambda t: A / pico * crudo(t)

    raise ValueError(args.perfil)


def amplitud_maxima(args):
    """Mayor |z| posible del perfil, sin offset [m]."""
    if args.perfil == "suma":
        return abs(args.amp) + abs(args.amp2)
    return abs(args.amp)


def descripcion(args):
    p = args.perfil
    if p == "seno":
        return f"seno: A = {args.amp:.3f} m, f = {args.freq:.2f} Hz"
    if p == "suma":
        return (f"suma: {args.amp:.3f} m a {args.freq:.2f} Hz + {args.amp2:.3f} m a "
                f"{args.freq2:.2f} Hz")
    if p == "cambio":
        return (f"cambio: A = {args.amp:.3f} m, f alterna {args.freq:.2f} <-> {args.freq2:.2f} Hz "
                f"cada {args.t_cambio:.0f} s")
    if p == "barrido":
        return (f"barrido: A = {args.amp:.3f} m, f entre {args.freq:.2f} y {args.freq2:.2f} Hz "
                f"(periodo {args.t_mod:.0f} s)")
    return (f"aleatorio: A = {args.amp:.3f} m, {args.n_comp} senos entre {args.freq:.2f} y "
            f"{args.freq2:.2f} Hz, semilla {args.semilla}")


def parser():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--perfil", choices=PERFILES, default="seno")
    ap.add_argument("--amp", type=float, default=0.125,
                    help="amplitud [m] (carrera 25 cm -> 0.125)")
    ap.add_argument("--freq", type=float, default=0.3, help="frecuencia [Hz] (o la menor del rango)")
    ap.add_argument("--freq2", type=float, default=0.45,
                    help="segunda frecuencia / mayor del rango [Hz] (suma, cambio, barrido, aleatorio)")
    ap.add_argument("--amp2", type=float, default=0.04, help="amplitud del segundo seno [m] (suma)")
    ap.add_argument("--t-cambio", type=float, default=20.0,
                    help="s simulados entre cambios de frecuencia (cambio)")
    ap.add_argument("--t-mod", type=float, default=40.0,
                    help="periodo de la variacion de frecuencia [s] (barrido)")
    ap.add_argument("--n-comp", type=int, default=4, help="senos que se suman (aleatorio)")
    ap.add_argument("--semilla", type=int, default=1, help="semilla (aleatorio)")
    ap.add_argument("--offset", type=float, default=0.0,
                    help="desplazamiento medio respecto a 0.45 m [m]")
    ap.add_argument("--ramp", type=float, default=3.0,
                    help="duracion de la rampa de entrada [s simulados]")
    ap.add_argument("--world", default="plataforma_oscilatoria",
                    help="nombre del mundo (para el topico del reloj)")
    ap.add_argument("--topic", default="/plataforma/cmd_z")
    return ap


def main():
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.model_pb2 import Model
    from gz.transport13 import Node

    ap = parser()
    args = ap.parse_args()

    if abs(args.offset) + amplitud_maxima(args) > LIMITE + 1e-9:
        ap.error(f"offset + amplitud maxima del perfil debe ser <= {LIMITE} m (carrera util)")
    perfil = crear_perfil(args)

    node = Node()
    pub = node.advertise(args.topic, Double)
    msg = Double()

    estado = {"t0": None, "t": 0.0, "z": 0.0, "n": 0, "real": None, "err_max": 0.0}
    lock = threading.Lock()

    def on_clock(c: Clock):
        t_sim = c.sim.sec + c.sim.nsec * 1e-9
        with lock:
            if estado["t0"] is None:
                estado["t0"] = t_sim
            t = t_sim - estado["t0"]
            r = min(1.0, t / args.ramp) if args.ramp > 0 else 1.0
            z = args.offset + r * perfil(t)
            estado["t"], estado["z"] = t, z
            estado["n"] += 1
        msg.data = z
        pub.publish(msg)

    def on_joint(m: Model):
        for j in m.joint:
            if j.name == "lift":
                with lock:
                    estado["real"] = j.axis1.position
                    estado["err_max"] = max(estado["err_max"], abs(j.axis1.position - estado["z"]))

    node.subscribe(Model, "/plataforma/joint_state", on_joint)
    clock_topic = f"/world/{args.world}/clock"
    if not node.subscribe(Clock, clock_topic, on_clock):
        raise SystemExit(f"No se pudo suscribir a {clock_topic}")

    print(f"Oscilando ({descripcion(args)}), offset = {args.offset:+.3f} m  ->  {args.topic}")
    print(f"Reloj: {clock_topic}. Esperando a que Gazebo este corriendo "
          "(boton Play si se lanzo sin -r)...")

    try:
        t_prev, wall_prev = None, time.time()
        while True:
            time.sleep(1.0)
            with lock:
                t, z, n = estado["t"], estado["z"], estado["n"]
                real, err_max = estado["real"], estado["err_max"]
                estado["err_max"] = 0.0
            if n == 0:
                continue
            wall = time.time()
            if t_prev is not None and wall > wall_prev:
                rtf = (t - t_prev) / (wall - wall_prev)
                txt_real = "  junta: sin datos" if real is None else \
                    f"  junta real {real:+.3f} m (err max {err_max * 1000:4.1f} mm)"
                print(f"t_sim = {t:7.2f} s   z = {z:+.3f} m{txt_real}   "
                      f"factor tiempo real ~ {rtf:.2f}")
                if real is not None and err_max > 0.02:
                    print("  AVISO: la plataforma no sigue la consigna"
                          + (" (esta en un tope de la junta)" if abs(real) > 0.2 else "")
                          + ". Reinicia Gazebo; si se repite, avisa en que momento paso.")
            t_prev, wall_prev = t, wall
    except KeyboardInterrupt:
        print("\nDetenido.")


if __name__ == "__main__":
    main()
