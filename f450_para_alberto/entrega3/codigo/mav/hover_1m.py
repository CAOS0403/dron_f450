#!/usr/bin/env python3
"""Hover a 1 m sobre un marcador ArUco: quieto en X-Y (camara) y en altura (distancia al marcador).

NUNCA arma, nunca despega ni aterriza. El piloto:
  1. Despega a mano en STABILIZE/ALT_HOLD y deja el dron mas o menos encima del marcador.
  2. Gira la perilla CH5 TODA a la derecha (GUIDED_NOGPS): el script toma el control.
  3. Para recuperar el mando: perilla a la izquierda (STABILIZE) o al centro (ALT_HOLD).
     El cambio es inmediato; el script deja de mandar en cuanto el modo no es GUIDED_NOGPS.

ABORTO AUTOMATICO: el unico cambio de modo que hace el script. Si estando en GUIDED_NOGPS pasa
algo de esto, pone ALT_HOLD y deja de mandar. Para volver a intentar NO hace falta reiniciar:
el piloto lleva la perilla al centro y otra vez a la derecha (ArduPilot solo cambia de modo
cuando la perilla se mueve) y el script vuelve a revisar las condiciones de entrada.
Condiciones de aborto:
  - al entrar a GUIDED no ve el marcador o la altura esta fuera de [--min-alt, alt+--max-over]
  - altura > alt + --max-over, o sube mas rapido que --max-vz durante 0.4 s
  - roll o pitch medidos > --max-tilt
  - pierde el marcador mas de --lost-abort s
  - la actitud de la Pixhawk llega vieja (> 0.5 s): enlace caido
  - bateria < --min-bat V
El piloto debe tener el gas AL CENTRO mientras esta en GUIDED: al abortar a ALT_HOLD el dron
se queda a la altura que tenga.

Uso:
  Prueba en seco (por defecto, no manda nada):  python3 hover_1m.py
  Vuelo:                                         python3 hover_1m.py --fly [--alt 1.0]

Control:
  X-Y: PD sobre la posicion del marcador (pdff.py, compensa la inclinacion) -> roll/pitch.
  Z:   con GUID_OPTIONS=0, thrust de SET_ATTITUDE_TARGET es velocidad vertical:
       0.5 = mantener altura, 1.0 = +PILOT_SPEED_UP, 0.0 = -PILOT_SPEED_DN.
       thrust = 0.5 + kz*(alt_obj - alt) - kzd*vel_subida, limitado a 0.5 +/- --max-dthrust.
  Sin marcador: nivelado y thrust 0.5 (la Pixhawk mantiene la altura con el barometro;
  el dron se puede ir de lado con el viento, el piloto debe recuperar el mando).
Video en http://10.42.0.1:8000 (Wi-Fi dron-pi) o http://192.168.137.242:8000 (cable).
"""
import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/aruco"))
sys.path.insert(0, os.path.expanduser("~/mav"))
from camstream import Camera, VideoServer, put_lines  # noqa: E402
from fc import FlightController  # noqa: E402
from pdff import PDFF, cam_to_level  # noqa: E402
from pad_aruco import PadDetector  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--fly", action="store_true", help="mandar comandos mientras el modo sea GUIDED_NOGPS")
p.add_argument("--alt", type=float, default=1.0, help="altura objetivo de la camara sobre el marcador (m)")
p.add_argument("--cam-yaw", type=float, default=180.0,
               help="giro de la camara respecto a la nariz (deg). 180 medido en vuelo el 2026-11-11 (con 0 la inclinacion movia el pad 2x la altura por rad: signos invertidos)")
p.add_argument("--kp", type=float, default=2.0, help="1/s^2 (vuelo 2026-11-11: con 1.0 no alcanzaba a frenar la deriva)")
p.add_argument("--kd", type=float, default=1.5, help="1/s")
p.add_argument("--max-deg", type=float, default=7.0, help="limite de roll/pitch (deg)")
p.add_argument("--kz", type=float, default=0.15, help="thrust por metro de error de altura")
p.add_argument("--kzd", type=float, default=0.05, help="amortiguamiento vertical (thrust por m/s)")
p.add_argument("--max-dthrust", type=float, default=0.12, help="limite de thrust alrededor de 0.5")
p.add_argument("--min-alt", type=float, default=0.3, help="debajo de esto no se pide bajar mas")
p.add_argument("--lost-timeout", type=float, default=0.3)
p.add_argument("--camera", type=int, default=0)
p.add_argument("--calib", default=os.path.expanduser("~/aruco/calib.npz"))
p.add_argument("--marker", action="append", default=[], help="ID:lado_m (default 1:0.18 y 2:0.02, como dice la hoja del pad)")
p.add_argument("--min-px", type=float, default=20.0, help="ignorar marcadores de lado menor (px): poco precisos")
p.add_argument("--max-over", type=float, default=0.5, help="abortar si la altura pasa alt + esto (m)")
p.add_argument("--max-vz", type=float, default=0.6, help="abortar si sube mas rapido que esto (m/s) por 0.4 s")
p.add_argument("--max-tilt", type=float, default=15.0, help="abortar si roll o pitch medidos pasan esto (deg)")
p.add_argument("--lost-abort", type=float, default=1.5, help="abortar si pierde el marcador mas de esto (s)")
p.add_argument("--min-bat", type=float, default=9.0, help="abortar con la bateria debajo de esto (V)")
p.add_argument("--max-jump", type=float, default=0.3, help="ignorar lecturas de altura que saltan mas que esto (m)")
args = p.parse_args()


def _on_sigterm(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _on_sigterm)

sizes = {int(i): float(s) for i, s in (m.split(":") for m in (args.marker or ["1:0.18", "2:0.02"]))}
calib = np.load(args.calib)
K, dist = calib["K"], calib["dist"]
detector = PadDetector()   # pad anidado: el ID 2 va dentro del ID 1


def side_px(corners):
    q = corners.reshape(4, 2)
    return float(np.mean([np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4)]))


def body_to_img(fwd, right):
    """Vector en el marco del dron (adelante, derecha) -> (dx, dy) en pixeles de la imagen."""
    c, s = math.cos(math.radians(args.cam_yaw)), math.sin(math.radians(args.cam_yaw))
    f_img, r_img = c * fwd + s * right, -s * fwd + c * right     # inversa de cam_to_level
    return r_img, -f_img


def marker_pose(corners, side):
    h = side / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (tvec.flatten(), cv2.Rodrigues(rvec)[0]) if ok else None


# Desplazamiento del centro del ID 1 visto desde el ID 2, en el marco del ID 2 (m).
# Se aprende solo cuando se ven los dos; asi el ID 2 da el mismo centro que el ID 1.
off2 = None
n_off2 = 0


fc = FlightController()
if args.fly:
    go = fc.get_param("GUID_OPTIONS")
    if go is None or int(go) & 8:
        raise SystemExit(f"GUID_OPTIONS={go}: el bit 8 (thrust directo) debe estar apagado para --fly")
xy = PDFF(kp=args.kp, kd=args.kd, max_deg=args.max_deg)
# la camara la usa un solo proceso: parar el video del servicio y devolverlo al salir
STREAM_SVC = "stream_vuelo"
stream_was_on = subprocess.run(["systemctl", "--user", "is-active", "--quiet", STREAM_SVC]).returncode == 0
if stream_was_on:
    subprocess.run(["systemctl", "--user", "stop", STREAM_SVC])
    time.sleep(1)
cam = Camera(args.camera)
video = VideoServer(max_fps=12)

os.makedirs(os.path.expanduser("~/mav/logs"), exist_ok=True)
log_path = os.path.expanduser(time.strftime("~/mav/logs/hover_%Y%m%d_%H%M%S.csv"))
log_file = open(log_path, "w", newline="")
log = csv.writer(log_file)
log.writerow(["t", "id", "e_fwd", "e_right", "alt", "vz_up", "roll_cmd", "pitch_cmd", "thrust",
              "roll", "pitch", "mode", "armed", "sending", "bat_v"])
print(f"{'VUELO (--fly)' if args.fly else 'PRUEBA EN SECO: no se manda nada'}  alt obj {args.alt:.2f} m"
      f"  cam_yaw {args.cam_yaw:.0f}  | log {log_path}", flush=True)

last_seen, last_print, t0 = 0.0, 0.0, time.monotonic()
alt_f, vz_f, t_alt = None, 0.0, None
abort_reason = None       # mientras la Pixhawk siga en GUIDED despues de abortar, no se manda
last_abort, t_last_abort = None, 0.0   # para mostrar el ultimo aborto en el video
was_guided = False
t_fast_climb = None
n_jumps = 0


def do_abort(reason):
    global abort_reason, last_abort, t_last_abort
    abort_reason = reason
    last_abort, t_last_abort = reason, time.monotonic()
    print(f"*** ABORTO: {reason} -> ALT_HOLD", flush=True)
    for _ in range(3):                      # nivelado y altura fija mientras cambia de modo
        fc.send_attitude(0, 0, thrust=0.5)
    ok = fc.set_mode("ALT_HOLD", timeout=1.5)
    print(f"*** modo ahora {fc.mode} ({'ok' if ok else 'NO CAMBIO: piloto, perilla al centro'})"
          " | para reintentar: perilla al centro y otra vez a la derecha", flush=True)


try:
    while True:
        gray = cam.gray()
        now = time.monotonic()
        corners, ids = detector.detect(gray)
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        tvecs, pxs, rots = {}, {}, {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(view, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                spx = side_px(c)
                if int(i) in sizes and spx >= args.min_px and (ps := marker_pose(c, sizes[int(i)])) is not None:
                    tvecs[int(i)], rots[int(i)], pxs[int(i)] = ps[0], ps[1], spx
        if 1 in tvecs and 2 in tvecs:   # aprender donde queda el centro del ID 1 respecto al ID 2
            o = rots[2].T @ (tvecs[1] - tvecs[2])
            if np.linalg.norm(o) < 0.12:
                off2 = o if off2 is None else off2 + 0.05 * (o - off2)
                n_off2 += 1
        if 2 in tvecs and off2 is not None and n_off2 >= 20:
            tvecs[2] = tvecs[2] + rots[2] @ off2   # ID 2 corregido al centro del pad
        # el ID 1 es la referencia; el ID 2 (ya corregido al centro) solo cuando no se ve el 1
        target = 1 if 1 in tvecs else (2 if 2 in tvecs else None)

        att = fc.attitude
        r_now, p_now = (att.roll, att.pitch) if att else (0.0, 0.0)
        att_age = time.time() - att._timestamp if att else 99.0
        guided = fc.mode == "GUIDED_NOGPS"
        if not guided:
            abort_reason = None         # ya salio de GUIDED: la proxima entrada se evalua de nuevo
        sending = args.fly and guided and abort_reason is None

        if target is not None:
            e = cam_to_level(tvecs[target], r_now, p_now, args.cam_yaw)   # [adelante, derecha, abajo]
            alt = float(e[2])
            if alt_f is not None and t_alt is not None and now - t_alt < 0.5 and abs(alt - alt_f) > args.max_jump:
                n_jumps += 1                # lectura imposible (salto): se trata como marcador no visto
                target = None
        if target is not None:
            last_seen = now
            if alt_f is None or t_alt is None or now - t_alt > 0.5:
                alt_f, vz_f = alt, 0.0
            else:
                dt = max(now - t_alt, 1e-3)
                new = alt_f + 0.4 * (alt - alt_f)
                vz_f += 0.3 * ((new - alt_f) / dt - vz_f)
                alt_f = new
            t_alt = now
            roll_cmd, pitch_cmd = xy.update(e[:2], t=now)
            err = args.alt - alt_f
            if alt_f < args.min_alt:
                err = max(err, 0.0)
            dth = max(-args.max_dthrust, min(args.max_dthrust, args.kz * err - args.kzd * vz_f))
            thrust = 0.5 + dth
            ir = []
            if abs(pitch_cmd) >= 0.3:
                ir.append(f"{'ADELANTE' if pitch_cmd < 0 else 'ATRAS'} {abs(pitch_cmd):.1f}deg")
            if abs(roll_cmd) >= 0.3:
                ir.append(f"{'DERECHA' if roll_cmd > 0 else 'IZQUIERDA'} {abs(roll_cmd):.1f}deg")
            if abs(dth) >= 0.02:
                ir.append("SUBIR" if dth > 0 else "BAJAR")
            lines = [f"ID {target} ({pxs[target]:.0f}px)  marcador: adelante={e[0]:+.2f} derecha={e[1]:+.2f} m",
                     f"altura {alt_f:.2f} m (obj {args.alt:.2f})  vz {vz_f:+.2f} m/s",
                     f"cmd roll {roll_cmd:+.1f}  pitch {pitch_cmd:+.1f}  thrust {thrust:.2f}",
                     "DRON VA: " + (" + ".join(ir) if ir else "QUIETO")]
        else:
            if now - last_seen > args.lost_timeout:
                xy.reset()
                t_alt = None
            e, roll_cmd, pitch_cmd, thrust = None, 0.0, 0.0, 0.5
            lines = ["SIN MARCADOR: nivelado, altura por barometro", "piloto: listo para tomar el mando"]

        # ---- protecciones (solo mientras el script tiene el mando) ----
        if sending:
            reason = None
            if not was_guided:          # recien entrado a GUIDED: exigir buenas condiciones
                if target is None:
                    reason = "entro a GUIDED sin ver el marcador"
                elif not (args.min_alt <= alt_f <= args.alt + args.max_over):
                    reason = f"entro a GUIDED a {alt_f:.2f} m, fuera de [{args.min_alt}, {args.alt + args.max_over:.2f}]"
            if reason is None and att_age > 0.5:
                reason = f"actitud de la Pixhawk vieja ({att_age:.1f} s): enlace"
            if reason is None and max(abs(math.degrees(r_now)), abs(math.degrees(p_now))) > args.max_tilt:
                reason = f"inclinacion {math.degrees(r_now):+.0f}/{math.degrees(p_now):+.0f} deg"
            if reason is None and now - last_seen > args.lost_abort:
                reason = f"marcador perdido {now - last_seen:.1f} s"
            if reason is None and target is not None and alt_f > args.alt + args.max_over:
                reason = f"muy alto: {alt_f:.2f} m"
            if target is not None and vz_f > args.max_vz:
                t_fast_climb = t_fast_climb or now
                if reason is None and now - t_fast_climb > 0.4:
                    reason = f"sube muy rapido: {vz_f:+.2f} m/s"
            else:
                t_fast_climb = None
            if reason is None and fc.battery_v and fc.battery_v < args.min_bat:
                reason = f"bateria {fc.battery_v:.1f} V"
            if reason:
                do_abort(reason)
                sending = False
        was_guided = guided

        if sending:
            fc.send_attitude(roll_cmd, pitch_cmd, thrust=thrust)
        elif not guided:
            fc.yaw_hold = None          # al entrar a GUIDED_NOGPS se fija el rumbo de ese momento

        log.writerow([f"{now - t0:.3f}", target if target is not None else "",
                      *(f"{v:.4f}" for v in (e if e is not None else (np.nan,) * 3)),
                      f"{vz_f:.3f}" if target is not None else "",
                      f"{roll_cmd:.2f}", f"{pitch_cmd:.2f}", f"{thrust:.3f}",
                      f"{math.degrees(r_now):.2f}", f"{math.degrees(p_now):.2f}",
                      fc.mode, int(fc.armed), int(sending), fc.battery_v or ""])

        if abort_reason:
            st = f"ABORTADO ({abort_reason})"
        elif last_abort and now - t_last_abort < 8 and not sending:
            st = f"ABORTADO ({last_abort}) - perilla al centro y otra vez a la derecha para reintentar"
        else:
            st = "MANDANDO" if sending else ("esperando GUIDED_NOGPS (CH5 a la derecha)" if args.fly else "PRUEBA EN SECO")
        bat = fc.battery_v
        h, w = view.shape[:2]
        c = (w // 2, h // 2)
        cv2.drawMarker(view, c, (255, 255, 0), cv2.MARKER_CROSS, 40, 2)
        # hacia donde queda la nariz (brazos rojos) en la imagen
        nx, ny = body_to_img(1.0, 0.0)
        tip = (int(c[0] + nx * 330), int(c[1] + ny * 330))
        cv2.arrowedLine(view, c, tip, (255, 255, 0), 2, tipLength=0.08)
        cv2.putText(view, "NARIZ", (tip[0] - 40, tip[1] + (30 if ny < 0 else -15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 0), 2)
        if target is not None:
            # flecha roja = hacia donde se moveria el dron, dibujada en la imagen (ya girada)
            dx, dy = body_to_img(-pitch_cmd, roll_cmd)
            cv2.arrowedLine(view, c, (int(c[0] + dx * 25), int(c[1] + dy * 25)), (0, 0, 255), 6, tipLength=0.25)
        put_lines(view, [f"{fc.mode}  armado={fc.armed}  {st}" + (f"  bat={bat:.1f}V" if bat else "")] + lines,
                  color=(0, 0, 255) if sending else (0, 255, 0))
        video.publish(cv2.resize(view, (640, 400), interpolation=cv2.INTER_AREA))
        if now - last_print > 0.25:
            last_print = now
            print(" | ".join([st] + lines), flush=True)
except KeyboardInterrupt:
    pass
finally:
    if args.fly and fc.mode == "GUIDED_NOGPS" and abort_reason is None:
        for _ in range(5):              # dejarlo nivelado manteniendo altura
            fc.send_attitude(0, 0, thrust=0.5)
            time.sleep(0.05)
    log_file.close()
    fc.close()
    print(f"Log guardado en {log_path}")
    if stream_was_on:
        cam.cam.close()
        subprocess.run(["systemctl", "--user", "start", STREAM_SVC])
