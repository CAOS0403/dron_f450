#!/usr/bin/env python3
"""
Mueve la plataforma oscilatoria en Gazebo siguiendo el RELOJ DE SIMULACION.

Vertical (junta lift) con --perfil y, desde el 8 nov 2026, horizontal (juntas mov_x,
mov_y) con --xy zigzag: zigzag simetrico con perfil trapezoidal que se detiene en cada
vertice (scripts/trayectoria_xy.py). Los dos movimientos son independientes y se
pueden combinar.

Perfiles verticales (--perfil):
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
  azar      como el Arduino plataforma_oleaje_zigzag_azar.ino (23-24 nov 2026, el de los
            vuelos 120-147): cada ciclo es un coseno completo z = -A cos(2 pi f_k t') que
            empieza y termina en el extremo inferior, con f_k al azar entre f y f2 en pasos de
            0.01 Hz (semilla --semilla); no hay saltos de posicion ni de velocidad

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
  python3 oscilar_plataforma.py --amp 0 --xy zigzag     # solo zigzag X-Y (0.10 m/s)
  python3 oscilar_plataforma.py --freq 0.2 --xy zigzag --xy-vel 0.15
  python3 oscilar_plataforma.py --xy zigzag --xy-modo ida_vuelta --xy-angulo 90
Ctrl+C la detiene (la plataforma se queda en la ultima posicion).

Vigilancia: tambien lee /plataforma/joint_state y avisa si una junta no sigue
la consigna (por ejemplo, si quedo atorada en un tope).
"""
import argparse
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import trayectoria_xy  # noqa: E402

LIMITE = 0.15     # carrera util de la junta prismatica [m] (topes de la junta a +-0.25)
LIMITE_XY = 0.95  # carrera util de mov_x y mov_y [m] (topes de las juntas a +-1.10)

PERFILES = ("seno", "suma", "cambio", "barrido", "aleatorio", "azar")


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

    if args.perfil == "azar":
        import bisect
        import random
        rnd = random.Random(args.semilla)
        lo, hi = sorted((f, f2))
        pasos = int(round((hi - lo) / 0.01))
        inicios, frecs, t = [], [], 0.0
        while t < 4000.0:                    # mas que cualquier sesion
            fk = lo + 0.01 * rnd.randint(0, pasos)
            inicios.append(t)
            frecs.append(fk)
            t += 1.0 / fk

        def z(t):
            k = max(0, bisect.bisect_right(inicios, t) - 1)
            return -A * math.cos(2.0 * math.pi * frecs[k] * (t - inicios[k]))
        z.ciclos = list(zip(inicios, frecs))
        return z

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
    if p == "azar":
        return (f"azar: A = {args.amp:.3f} m (carrera {2 * args.amp:.2f} m), un ciclo por frecuencia al azar "
                f"entre {args.freq:.2f} y {args.freq2:.2f} Hz (pasos de 0.01), semilla {args.semilla}")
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
    ap.add_argument("--semilla", type=int, default=1, help="semilla (aleatorio, azar)")
    ap.add_argument("--offset", type=float, default=0.0,
                    help="desplazamiento medio respecto a 0.45 m [m]")
    ap.add_argument("--ramp", type=float, default=3.0,
                    help="duracion de la rampa de entrada [s simulados]")
    ap.add_argument("--world", default="plataforma_oscilatoria",
                    help="nombre del mundo (para el topico del reloj)")
    ap.add_argument("--topic", default="/plataforma/cmd_z")
    trayectoria_xy.agregar_argumentos(ap)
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
    tray = trayectoria_xy.crear_trayectoria(args)
    if tray is not None:
        ex, ey = tray.extension()
        if max(ex, ey) > LIMITE_XY + 1e-9:
            ap.error(f"el zigzag llega a |x| = {ex:.2f} m, |y| = {ey:.2f} m: maximo {LIMITE_XY} m")

    node = Node()
    pub = node.advertise(args.topic, Double)
    pub_x = node.advertise("/plataforma/cmd_x", Double) if tray is not None else None
    pub_y = node.advertise("/plataforma/cmd_y", Double) if tray is not None else None
    msg, msg_x, msg_y = Double(), Double(), Double()

    estado = {"t0": None, "t": 0.0, "z": 0.0, "xy": (0.0, 0.0), "n": 0, "real": None,
              "real_xy": None, "err_max": 0.0, "err_xy_max": 0.0}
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
            if tray is not None:
                estado["xy"] = tray(t)[:2]
            xy = estado["xy"]
        msg.data = z
        pub.publish(msg)
        if tray is not None:
            msg_x.data, msg_y.data = xy
            pub_x.publish(msg_x)
            pub_y.publish(msg_y)

    def on_joint(m: Model):
        pos = {j.name: j.axis1.position for j in m.joint}
        with lock:
            if "lift" in pos:
                estado["real"] = pos["lift"]
                estado["err_max"] = max(estado["err_max"], abs(pos["lift"] - estado["z"]))
            if "mov_x" in pos and "mov_y" in pos:
                estado["real_xy"] = (pos["mov_x"], pos["mov_y"])
                if tray is not None:
                    e = math.hypot(pos["mov_x"] - estado["xy"][0], pos["mov_y"] - estado["xy"][1])
                    estado["err_xy_max"] = max(estado["err_xy_max"], e)

    node.subscribe(Model, "/plataforma/joint_state", on_joint)
    clock_topic = f"/world/{args.world}/clock"
    if not node.subscribe(Clock, clock_topic, on_clock):
        raise SystemExit(f"No se pudo suscribir a {clock_topic}")

    print(f"Oscilando ({descripcion(args)}), offset = {args.offset:+.3f} m  ->  {args.topic}")
    if tray is not None:
        print(f"Horizontal: {tray.descripcion()}  ->  /plataforma/cmd_x, /plataforma/cmd_y")
    print(f"Reloj: {clock_topic}. Esperando a que Gazebo este corriendo "
          "(boton Play si se lanzo sin -r)...")

    aviso_xy = False
    try:
        t_prev, wall_prev = None, time.time()
        while True:
            time.sleep(1.0)
            with lock:
                t, z, n = estado["t"], estado["z"], estado["n"]
                real, err_max = estado["real"], estado["err_max"]
                xy, real_xy, err_xy = estado["xy"], estado["real_xy"], estado["err_xy_max"]
                estado["err_max"] = estado["err_xy_max"] = 0.0
            if n == 0:
                continue
            wall = time.time()
            if t_prev is not None and wall > wall_prev:
                rtf = (t - t_prev) / (wall - wall_prev)
                txt_real = "  junta: sin datos" if real is None else \
                    f"  junta real {real:+.3f} m (err max {err_max * 1000:4.1f} mm)"
                txt_xy = ""
                if tray is not None:
                    txt_xy = f"   xy ({xy[0]:+.3f}, {xy[1]:+.3f})"
                    txt_xy += "  mesa X-Y: sin datos" if real_xy is None else \
                        f" real ({real_xy[0]:+.3f}, {real_xy[1]:+.3f}) err max {err_xy * 1000:4.1f} mm"
                print(f"t_sim = {t:7.2f} s   z = {z:+.3f} m{txt_real}{txt_xy}   "
                      f"factor tiempo real ~ {rtf:.2f}")
                if real is not None and err_max > 0.02:
                    print("  AVISO: la plataforma no sigue la consigna"
                          + (" (esta en un tope de la junta)" if abs(real) > 0.2 else "")
                          + ". Reinicia Gazebo; si se repite, avisa en que momento paso.")
                if tray is not None and real_xy is None and t > 3 and not aviso_xy:
                    aviso_xy = True
                    print("  AVISO: /plataforma/joint_state no trae mov_x/mov_y: el modelo de la "
                          "plataforma es de una version anterior (reemplaza la carpeta del paquete y reinicia Gazebo).")
                if real_xy is not None and err_xy > 0.02:
                    print("  AVISO: la mesa X-Y no sigue la consigna (error > 2 cm).")
            t_prev, wall_prev = t, wall
    except KeyboardInterrupt:
        print("\nDetenido.")


if __name__ == "__main__":
    main()
