#!/usr/bin/env python3
"""Prueba de banco de SET_ATTITUDE_TARGET en GUIDED_NOGPS.  *** SIN HELICES ***

Nivel 1 (por defecto, no arma): cambia a GUIDED_NOGPS, manda escalones de roll/pitch y
muestra el objetivo que ArduPilot acepto (nav_roll/nav_pitch). Comprueba la cadena de mando.

    python3 bench_test.py

Nivel 2 (--spin): arma y sube el empuje para que los motores giren. Asi se ve en las
salidas PWM que cada escalon mueve los motores correctos. Necesita bateria conectada.

    python3 bench_test.py --spin

Motores quad X de ArduPilot: M1 del-der, M2 tras-izq, M3 del-izq, M4 tras-der.
  roll +  (ir a la derecha)  -> suben M2, M3 (lado izquierdo)
  pitch - (ir adelante)      -> suben M2, M4 (atras)
En el piso el dron no se inclina, asi que el integrador hace que los motores se vayan
a un lado: es normal en banco. Ctrl-C en cualquier momento: desarma y pasa a STABILIZE.
"""
import argparse
import time

from fc import FlightController, MAV

parser = argparse.ArgumentParser()
parser.add_argument("--spin", action="store_true", help="armar y girar motores (SIN HELICES)")
parser.add_argument("--force-arm", action="store_true", help="saltar prearm checks (solo banco)")
parser.add_argument("--angle", type=float, default=5.0, help="tamano del escalon (deg)")
parser.add_argument("--step", type=float, default=2.0, help="duracion de cada escalon (s)")
parser.add_argument("--thrust", type=float, default=0.6, help="empuje con --spin (0.5 = mantener altura)")
args = parser.parse_args()

if args.spin and input('Motores van a girar. Escribe "sin helices" para seguir: ').strip().lower() != "sin helices":
    raise SystemExit("Cancelado.")

a = args.angle
steps = [("nivel", 0, 0), ("roll +", a, 0), ("roll -", -a, 0), ("nivel", 0, 0),
         ("pitch -", 0, -a), ("pitch +", 0, a), ("nivel", 0, 0)]
thrust = args.thrust if args.spin else 0.5

fc = FlightController()
fc.set_rate(MAV.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10)
fc.set_rate(MAV.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT, 10)

try:
    if not fc.set_mode("GUIDED_NOGPS"):
        raise SystemExit(f"No entro a GUIDED_NOGPS (modo actual {fc.mode}). Revisa los mensajes [FC].")
    print("Modo GUIDED_NOGPS")
    if args.spin:
        if not fc.arm(force=args.force_arm):
            raise SystemExit("No armo. Revisa los mensajes [FC] (PreArm...) o usa --force-arm.")
        print("ARMADO")

    for name, roll, pitch in steps:
        t0, last = time.time(), 0
        while time.time() - t0 < args.step:
            fc.send_attitude(roll, pitch, thrust=thrust)
            if time.time() - last > 0.25 and fc.attitude:
                last = time.time()
                att = fc.attitude
                tgt = f"objetivo r={fc.nav.nav_roll:+5.1f} p={fc.nav.nav_pitch:+5.1f} | " if fc.nav else ""
                pwm = f" PWM {fc.servo.servo1_raw} {fc.servo.servo2_raw} {fc.servo.servo3_raw} {fc.servo.servo4_raw}" if fc.servo else ""
                print(f"{name:8s} cmd r={roll:+5.1f} p={pitch:+5.1f} | {tgt}"
                      f"medido r={att.roll * 57.3:+5.1f} p={att.pitch * 57.3:+5.1f}{pwm}", flush=True)
            time.sleep(0.05)       # 20 Hz
finally:
    fc.send_attitude(0, 0, thrust=0.5)
    if fc.armed:
        fc.disarm(force=True)
        print("Desarmado")
    fc.set_mode("STABILIZE")
    print(f"Modo {fc.mode}")
    fc.close()
