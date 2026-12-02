#!/usr/bin/env python3
"""Vibracion por motor CON HELICES. EL DRON DEBE ESTAR SUJETO A LA MESA.
Prende un motor a la vez (MAV_CMD_DO_MOTOR_TEST, orden de prueba A-D) y mide VIBRATION y clipping.
uso: vibe_motor.py PCT SEG   (PCT max 35)"""
import sys, time, statistics as st
from pymavlink import mavutil
pct = float(sys.argv[1]); seg = float(sys.argv[2])
assert pct <= 50 and seg <= 4, "limite 50% y 4 s"
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551"); m.wait_heartbeat(timeout=10)
m.mav.command_long_send(m.target_system, m.target_component, 511, 0, 241, 20000, 0, 0, 0, 0, 0)  # VIBRATION 50 Hz
m.mav.command_long_send(m.target_system, m.target_component, 511, 0, 36, 20000, 0, 0, 0, 0, 0)   # SERVO_OUTPUT_RAW

def medir(t):
    v, clip0, pwm = [], None, []
    end = time.time() + t
    while time.time() < end:
        x = m.recv_match(type=["VIBRATION", "SERVO_OUTPUT_RAW", "STATUSTEXT"], blocking=True, timeout=0.5)
        if not x: continue
        k = x.get_type()
        if k == "VIBRATION":
            v.append((x.vibration_x, x.vibration_y, x.vibration_z, x.clipping_0))
        elif k == "SERVO_OUTPUT_RAW":
            pwm.append([x.servo1_raw, x.servo2_raw, x.servo3_raw, x.servo4_raw])
        elif "PreArm" not in x.text:
            print("  FC:", x.text)
    return v, pwm

def resumen(nombre, v, pwm):
    if not v: print(nombre, "sin datos"); return
    s = v[len(v) // 3:]                      # descartar el arranque del motor
    mx, my, mz = (st.mean(a[i] for a in s) for i in range(3))
    clip = v[-1][3] - v[0][3]
    p = [max(c) for c in zip(*pwm)] if pwm else "-"
    print(f"{nombre:10s} vib x {mx:5.1f}  y {my:5.1f}  z {mz:5.1f}  (max z {max(a[2] for a in s):5.1f})  clipping +{clip}  PWM max {p}", flush=True)

v, p = medir(2); resumen("REPOSO", v, p)
for k, n in enumerate("ABCD", 1):
    ack = None
    m.mav.command_long_send(m.target_system, m.target_component, 209, 0, k, 0, pct, seg, 1, 0, 0)
    v, p = medir(seg + 0.3)
    resumen(f"motor {n}", v, p)
    medir(2.0)   # que pare del todo
