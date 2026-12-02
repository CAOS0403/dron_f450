#!/usr/bin/env python3
"""Aterrizaje de precision: ArUco (camara hacia abajo) -> PD+FF -> SET_ATTITUDE_TARGET.

Fuera de --bench el script NUNCA arma ni cambia de modo. Tres formas de usarlo:

  Prueba (por defecto): calcula y muestra roll/pitch, pero no manda nada a la Pixhawk.
    Mueve el marcador bajo la camara (o el dron sobre el marcador) y revisa los signos.
      python3 precland.py

  Vuelo (--fly): solo manda comandos mientras la Pixhawk esta en GUIDED_NOGPS.
    El piloto despega en ALT_HOLD/LOITER, cambia a GUIDED_NOGPS desde el radio y el script
    toma el control; volver a otro modo desde el radio le quita el control al instante.
      python3 precland.py --fly [--descend 0.4]

  Banco (--bench --sin-helices): SOLO SIN HELICES. Pone GUID_OPTIONS=8 (thrust = empuje
    directo) y los integradores ATC_RAT_*_I en 0.0001 (ArduPilot no arma con 0; en el piso el dron no puede inclinarse y
    el I satura los motores), cambia a GUIDED_NOGPS, arma y mantiene un empuje fijo
    (--bench-thrust) para ver como reparten los motores lo que pide el ArUco. Al salir
    (Ctrl-C, kill o --bench-time) desarma, vuelve a STABILIZE y restaura los parametros.
    Los valores originales se guardan en logs/bench_params_backup.json; si el script muere
    sin restaurar (kill -9, corte de luz), el siguiente arranque los restaura primero.
      python3 precland.py --bench --sin-helices
    Motores quad X: M1 del-der, M2 tras-izq, M3 del-izq, M4 tras-der.
      marcador adelante -> pitch- -> suben M2, M4     marcador derecha -> roll+ -> suben M2, M3

Signos esperados (camara con la parte de arriba de la imagen hacia la nariz):
  marcador adelante del dron  -> pitch negativo (nariz abajo)
  marcador a la derecha       -> roll positivo
Video con overlay en http://192.168.137.242:8000 (cable) o http://10.42.0.1:8000 (Wi-Fi dron-pi)
y registro CSV en logs/.
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/aruco"))
from camstream import Camera, VideoServer, put_lines  # noqa: E402
from fc import FlightController  # noqa: E402
from pdff import PDFF, cam_to_level  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--fly", action="store_true", help="mandar comandos cuando el modo sea GUIDED_NOGPS")
parser.add_argument("--camera", type=int, default=0)
parser.add_argument("--calib", default=os.path.expanduser("~/aruco/calib.npz"))
parser.add_argument("--dict", default="DICT_4X4_50")
parser.add_argument("--marker", action="append", default=[], help="ID:lado_m (default 1:0.18 y 2:0.05)")
parser.add_argument("--cam-yaw", type=float, default=0.0, help="giro de la camara respecto a la nariz (deg)")
parser.add_argument("--kp", type=float, default=1.2)
parser.add_argument("--kd", type=float, default=0.8)
parser.add_argument("--max-deg", type=float, default=8.0, help="limite de roll/pitch")
parser.add_argument("--descend", type=float, default=0.5,
                    help="thrust al estar centrado (0.5 = mantener altura, <0.5 baja)")
parser.add_argument("--center-tol", type=float, default=0.10, help="radio (m) para considerar centrado")
parser.add_argument("--bench", action="store_true", help="armar en banco SIN HELICES (ver arriba)")
parser.add_argument("--sin-helices", action="store_true", help="confirma que no hay helices (requerido con --bench)")
parser.add_argument("--bench-thrust", type=float, default=0.30, help="empuje fijo en banco (0..1)")
parser.add_argument("--bench-time", type=float, default=120.0, help="s maximos armado en banco")
parser.add_argument("--lost-timeout", type=float, default=0.3, help="s sin marcador antes de nivelar")
args = parser.parse_args()
if args.bench and args.fly:
    parser.error("--bench y --fly no van juntos")
if args.bench and not args.sin_helices:
    parser.error("--bench arma los motores: quita las helices y agrega --sin-helices")
# kill (SIGTERM) tambien pasa por el finally: desarmar y restaurar
def _on_sigterm(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _on_sigterm)

sizes = {int(i): float(s) for i, s in (m.split(":") for m in (args.marker or ["1:0.18", "2:0.05"]))}
calib = np.load(args.calib)
K, dist = calib["K"], calib["dist"]
detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
    cv2.aruco.DetectorParameters())


def draw_decision(view, roll_cmd, pitch_cmd, marker_px, centered, have_target):
    """Flecha desde el centro hacia donde el dron decide ir (arriba de la imagen = nariz)."""
    h, w = view.shape[:2]
    c = (w // 2, h // 2)
    cv2.drawMarker(view, c, (255, 255, 0), cv2.MARKER_CROSS, 40, 2)
    if marker_px is not None:
        cv2.line(view, c, marker_px, (255, 255, 0), 1)
    if not have_target:
        word, color = "SIN MARCADOR: NIVELAR", (0, 165, 255)
    else:
        k = 25  # px por grado
        tip = (int(c[0] + roll_cmd * k), int(c[1] + pitch_cmd * k))
        cv2.arrowedLine(view, c, tip, (0, 0, 255), 6, tipLength=0.25)
        parts = []
        if abs(pitch_cmd) >= 0.2:
            parts.append(f"{'ADELANTE' if pitch_cmd < 0 else 'ATRAS'} {abs(pitch_cmd):.1f}deg")
        if abs(roll_cmd) >= 0.2:
            parts.append(f"{'DERECHA' if roll_cmd > 0 else 'IZQUIERDA'} {abs(roll_cmd):.1f}deg")
        word = "IR " + " + ".join(parts) if parts else "QUIETO"
        if centered:
            word += "  | CENTRADO"
        color = (0, 255, 0) if centered else (0, 0, 255)
    cv2.putText(view, word, (10, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 0), 6)
    cv2.putText(view, word, (10, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 1.1, color, 2)
    return word


def marker_tvec(corners, side):
    h = side / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, _, tvec = cv2.solvePnP(obj, corners.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return tvec.flatten() if ok else None


try:
    fc = FlightController()
except RuntimeError as err:
    if args.fly or args.bench:
        raise
    print(f"AVISO: {err}\nSigo solo con vision (sin compensar inclinacion).", flush=True)

    class NoFC:  # sustituto para probar la vision sin Pixhawk
        attitude, mode, armed, yaw_hold = None, "SIN PIXHAWK", False, None

        def send_attitude(self, *a, **kw):
            pass

        def close(self):
            pass

    fc = NoFC()
ctl = PDFF(kp=args.kp, kd=args.kd, max_deg=args.max_deg)
cam = Camera(args.camera)
video = VideoServer()

os.makedirs(os.path.expanduser("~/mav/logs"), exist_ok=True)
log_path = os.path.expanduser(time.strftime("~/mav/logs/precland_%Y%m%d_%H%M%S.csv"))
log_file = open(log_path, "w", newline="")
log = csv.writer(log_file)
log.writerow(["t", "id", "e_fwd", "e_right", "alt", "edot_fwd", "edot_right",
              "roll_cmd", "pitch_cmd", "thrust", "roll", "pitch", "mode", "sending"])
mode_name = "BANCO (--bench)" if args.bench else "VUELO (--fly)" if args.fly else "PRUEBA: no se manda nada"
print(f"{mode_name}  | log {log_path}", flush=True)

BENCH_PARAMS = {"GUID_OPTIONS": 8, "ATC_RAT_RLL_I": 0.0001, "ATC_RAT_PIT_I": 0.0001, "ATC_RAT_YAW_I": 0.0001}  # ArduPilot no arma con I=0
backup_path = os.path.expanduser("~/mav/logs/bench_params_backup.json")
params_orig = None


def restore_params(orig):
    ok = all(fc.set_param(n, v) for n, v in orig.items())
    if ok and os.path.exists(backup_path):
        os.remove(backup_path)
    return ok


if isinstance(fc, FlightController):
    from fc import MAV  # noqa: E402
    fc.set_rate(MAV.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 10)
    fc.set_rate(MAV.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT, 10)
if isinstance(fc, FlightController) and os.path.exists(backup_path):
    pending = json.load(open(backup_path))
    print(f"Restaurando parametros de un banco que no termino bien: {pending}", flush=True)
    if not restore_params(pending):
        raise SystemExit("No pude restaurar los parametros del respaldo, revisalos en Mission Planner")
if args.bench:
    params_orig = {n: fc.get_param(n) for n in BENCH_PARAMS}
    if None in params_orig.values():
        raise SystemExit(f"No pude leer los parametros: {params_orig}")
    json.dump(params_orig, open(backup_path, "w"))
    print(f"Originales guardados en {backup_path}: {params_orig}", flush=True)
    if not all(fc.set_param(n, v) for n, v in BENCH_PARAMS.items()):
        restore_params(params_orig)
        raise SystemExit("No pude poner los parametros de banco")
    if not fc.set_mode("GUIDED_NOGPS"):
        restore_params(params_orig)
        raise SystemExit(f"No entro a GUIDED_NOGPS (modo {fc.mode})")
    for _ in range(10):                          # empuje fijo antes de armar
        fc.send_attitude(0, 0, thrust=args.bench_thrust)
        time.sleep(0.05)
    if not fc.arm():
        fc.set_mode("STABILIZE")
        restore_params(params_orig)
        raise SystemExit("No armo: revisa [FC] arriba (safety switch en rojo fijo, bateria conectada)")
    print(f"ARMADO en banco, empuje {args.bench_thrust:.2f}, maximo {args.bench_time:.0f} s", flush=True)

last_seen, last_print, t_start = 0.0, 0.0, time.monotonic()
try:
    while True:
        gray = cam.gray()
        now = time.monotonic()
        corners, ids, _ = detector.detectMarkers(gray)
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        tvecs, centers_px = {}, {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(view, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                if i in sizes and (tv := marker_tvec(c, sizes[i])) is not None:
                    tvecs[int(i)] = tv
                    centers_px[int(i)] = tuple(int(v) for v in c.reshape(4, 2).mean(axis=0))
        target = min(tvecs, key=lambda i: sizes[i]) if tvecs else None   # el mas chico = mas preciso

        att = fc.attitude
        roll_now, pitch_now = (att.roll, att.pitch) if att else (0.0, 0.0)
        sending = (args.fly or args.bench) and fc.mode == "GUIDED_NOGPS"
        if args.bench and (now - t_start > args.bench_time or not fc.armed):
            print("Fin del banco (tiempo maximo o se desarmo)", flush=True)
            break

        if target is not None:
            last_seen = now
            e = cam_to_level(tvecs[target], roll_now, pitch_now, args.cam_yaw)
            roll_cmd, pitch_cmd = ctl.update(e[:2], t=now)
            centered = math.hypot(e[0], e[1]) < args.center_tol
            marker_px = centers_px[target]
            thrust = args.bench_thrust if args.bench else (args.descend if centered else 0.5)
            lines = [f"ID {target}  adelante={e[0]:+.2f} derecha={e[1]:+.2f} alt={e[2]:.2f} m",
                     f"cmd roll={roll_cmd:+.1f} pitch={pitch_cmd:+.1f} thrust={thrust:.2f}"
                     + ("  CENTRADO" if centered else "")]
            log.writerow([f"{now - t_start:.3f}", target, *(f"{v:.4f}" for v in e), *(f"{v:.4f}" for v in ctl.e_dot),
                          f"{roll_cmd:.2f}", f"{pitch_cmd:.2f}", f"{thrust:.2f}",
                          f"{math.degrees(roll_now):.2f}", f"{math.degrees(pitch_now):.2f}", fc.mode, int(sending)])
        else:
            if now - last_seen > args.lost_timeout:
                ctl.reset()
            roll_cmd, pitch_cmd, e, centered, marker_px = 0.0, 0.0, None, False, None
            thrust = args.bench_thrust if args.bench else 0.5
            lines = ["Sin marcador -> nivelado, mantener altura"]

        if sending:
            fc.send_attitude(roll_cmd, pitch_cmd, thrust=thrust)
        else:
            fc.yaw_hold = None                   # al entrar a GUIDED_NOGPS se fija el rumbo de ese momento

        status = "MANDANDO" if sending else ("esperando GUIDED_NOGPS" if args.fly or args.bench else "PRUEBA")
        decision = draw_decision(view, roll_cmd, pitch_cmd, marker_px, centered, target is not None)
        att_line = ""
        if att:
            att_line = f"medido r={math.degrees(roll_now):+.1f} p={math.degrees(pitch_now):+.1f}"
        if getattr(fc, "nav", None):
            att_line += f"  objetivo FC r={fc.nav.nav_roll:+.1f} p={fc.nav.nav_pitch:+.1f}"
        if att_line:
            lines.append(att_line)
        if getattr(fc, "servo", None) and fc.armed:
            sv = fc.servo
            pwm = [sv.servo1_raw, sv.servo2_raw, sv.servo3_raw, sv.servo4_raw]
            lines.append("PWM M1 %d  M2 %d  M3 %d  M4 %d" % tuple(pwm))
            # barras: M3 M1 arriba (adelante), M2 M4 abajo (atras), vista desde arriba
            for k, (cx, cy) in zip(range(4), [(1180, 560), (1060, 760), (1060, 560), (1180, 760)]):
                frac = min(1.0, max(0.0, (pwm[k] - 1000) / 1000))
                cv2.rectangle(view, (cx - 25, cy - 150), (cx + 25, cy), (80, 80, 80), 2)
                cv2.rectangle(view, (cx - 25, int(cy - 150 * frac)), (cx + 25, cy), (0, 0, 255), -1)
                cv2.putText(view, f"M{k + 1}", (cx - 20, cy + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        bat = getattr(fc, "battery_v", None)
        put_lines(view, [f"{fc.mode}  armado={fc.armed}  {status}" + (f"  bat={bat:.1f}V" if bat else "")] + lines,
                  color=(0, 0, 255) if sending else (0, 255, 0))
        video.publish(view)

        if now - last_print > 0.25:
            last_print = now
            print(" | ".join([status, decision] + lines), flush=True)
except KeyboardInterrupt:
    pass
finally:
    if args.bench:
        if fc.armed:
            fc.disarm(force=True)
        fc.set_mode("STABILIZE")
        ok = restore_params(params_orig)
        print(f"Banco terminado: armado={fc.armed} modo={fc.mode} parametros restaurados={ok}", flush=True)
    elif args.fly and fc.mode == "GUIDED_NOGPS":
        for _ in range(5):                       # dejarlo nivelado manteniendo altura
            fc.send_attitude(0, 0, thrust=0.5)
            time.sleep(0.05)
    log_file.close()
    fc.close()
    print(f"Log guardado en {log_path}")
