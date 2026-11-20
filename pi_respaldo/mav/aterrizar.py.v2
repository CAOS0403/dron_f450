#!/usr/bin/env python3
"""Aterrizaje sobre el pad ArUco: baja centrado con la camara y termina en modo LAND.

Basado en hover_1m.py (mismo control X-Y y mismas protecciones). NUNCA arma ni despega. El piloto:
  1. Despega a mano y deja el dron encima del pad, entre --alt-min-entrada y --alt-max m.
  2. Gira la perilla CH5 TODA a la derecha (GUIDED_NOGPS): el script toma el control.
  3. Para recuperar el mando en cualquier momento: perilla a la izquierda (STABILIZE) o al centro.

Fases mientras esta en GUIDED_NOGPS:
  CENTRAR   mantiene la altura de entrada --hold s para estabilizarse.
  BAJAR     baja a --v-bajada m/s SOLO mientras el error horizontal sea < --radio-ok;
            si se sale, deja de bajar (mantiene altura) hasta volver a centrarse.
            Arriba usa el ID 1 (18 cm); cuando ya no cabe en la imagen (~0.4 m) sigue con el
            ID 2 anidado (2 cm), que se ve hasta con el dron posado (camara a 0.057 m).
            El radio permitido se achica con la altura (0.25*altura, minimo 4 cm).
  LAND      cuando la camara esta a <= --alt-final del pad (0.12 m = patas a ~6 cm), o si
            pierde el pad por debajo de --alt-ciego, pone el modo LAND: la Pixhawk baja recto a
            LAND_SPEED, detecta el suelo y DESARMA sola. En LAND ya no hay correccion por
            camara; con los sticks de roll/pitch el piloto puede corregir.
  Despues de LAND: perilla a la izquierda (STABILIZE) antes de volver a armar.

ABORTO a ALT_HOLD (igual que hover_1m): entra sin ver el pad o fuera de altura, sube de mas,
inclinacion > --max-tilt, pad perdido > --lost-abort s estando alto, enlace viejo, bateria baja.
Para reintentar: perilla al centro y otra vez a la derecha. Gas AL CENTRO mientras esta en GUIDED.

Uso:
  Prueba en seco (no manda nada, no cambia modos):  python3 aterrizar.py
  Vuelo:                                             python3 aterrizar.py --fly

Z: thrust de SET_ATTITUDE_TARGET es velocidad vertical (0.5 = mantener; debajo de 0.5 baja a
   (0.5-thrust)*2*WP_SPD_DN). thrust = 0.5 + v_ref/(2*WP_SPD_DN) + kz*(alt_ref-alt) - kzd*(vz-v_ref).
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
p.add_argument("--alt-max", type=float, default=1.8, help="altura maxima de la camara sobre el pad para entrar (m)")
p.add_argument("--alt-final", type=float, default=0.12,
               help="altura de la camara a la que pasa a LAND (m). Posado en el pad la camara queda a 0.057 m")
p.add_argument("--alt-suelo", type=float, default=0.057, help="altura de la camara con el dron posado en el pad (m), medida 2026-11-12")
p.add_argument("--alt-min-entrada", type=float, default=0.5, help="altura minima de la camara para entrar a GUIDED (m)")
p.add_argument("--alt-ciego", type=float, default=0.40, help="si pierde el pad por debajo de esta altura pasa a LAND (m)")
p.add_argument("--v-bajada", type=float, default=0.15, help="velocidad de bajada (m/s)")
p.add_argument("--radio-ok", type=float, default=0.12, help="solo baja si el error horizontal es menor (m)")
p.add_argument("--hold", type=float, default=2.0, help="segundos centrando antes de empezar a bajar")
p.add_argument("--cam-yaw", type=float, default=180.0,
               help="giro de la camara respecto a la nariz (deg). 180 medido en vuelo el 2026-11-11 (con 0 la inclinacion movia el pad 2x la altura por rad: signos invertidos)")
p.add_argument("--kp", type=float, default=2.0, help="1/s^2 (vuelo 2026-11-11: con 1.0 no alcanzaba a frenar la deriva)")
p.add_argument("--kd", type=float, default=1.5, help="1/s")
p.add_argument("--max-deg", type=float, default=7.0, help="limite de roll/pitch (deg)")
p.add_argument("--kz", type=float, default=0.10, help="thrust por metro de error de altura (0.10 usado en el vuelo del 2026-11-12)")
p.add_argument("--kzd", type=float, default=0.05, help="amortiguamiento vertical (thrust por m/s)")
p.add_argument("--max-dthrust", type=float, default=0.12, help="limite de thrust alrededor de 0.5")
p.add_argument("--lost-timeout", type=float, default=0.3)
p.add_argument("--camera", type=int, default=0)
p.add_argument("--calib", default=os.path.expanduser("~/aruco/calib.npz"))
p.add_argument("--marker", action="append", default=[], help="ID:lado_m (default 1:0.18 y 2:0.02, como dice la hoja del pad)")
p.add_argument("--min-px", type=float, default=20.0, help="ignorar marcadores de lado menor (px): poco precisos")
p.add_argument("--max-over", type=float, default=0.5, help="abortar si sube esto por encima de la altura de entrada (m)")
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
spd_dn = fc.get_param("WP_SPD_DN") or 1.5      # m/s que corresponde a thrust 0.0
land_spd = next((v for n in ("LAND_SPEED", "LAND_SPD_MS") if (v := fc.get_param(n, timeout=1.5)) is not None), None)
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
log_path = os.path.expanduser(time.strftime("~/mav/logs/aterrizar_%Y%m%d_%H%M%S.csv"))
log_file = open(log_path, "w", newline="")
log = csv.writer(log_file)
log.writerow(["t", "id", "e_fwd", "e_right", "alt", "vz_up", "roll_cmd", "pitch_cmd", "thrust",
              "roll", "pitch", "mode", "armed", "sending", "bat_v", "alt_ref", "fase"])
print(f"{'VUELO (--fly)' if args.fly else 'PRUEBA EN SECO: no se manda nada'}  ATERRIZAJE: baja a {args.v_bajada:.2f} m/s, LAND a {args.alt_final:.2f} m"
      f"  cam_yaw {args.cam_yaw:.0f}  WP_SPD_DN {spd_dn}  LAND_SPEED {land_spd}  | log {log_path}", flush=True)

last_seen, last_print, t0 = 0.0, 0.0, time.monotonic()
alt_f, vz_f, t_alt = None, 0.0, None
abort_reason = None       # mientras la Pixhawk siga en GUIDED despues de abortar, no se manda
last_abort, t_last_abort = None, 0.0   # para mostrar el ultimo aborto en el video
was_guided = False
t_fast_climb = None
n_jumps = 0
alt_ref, alt_top, t_entry, t_prev = None, args.alt_max, 0.0, None   # estado de la bajada
fase = "-"
landed_cmd = False        # ya se pidio LAND en esta entrada a GUIDED
t_land_msg = 0.0
alt_low = None            # ultima altura valida (para decidir LAND si se pierde el pad estando bajo)


def do_land(why):
    """Tramo final: modo LAND (la Pixhawk baja recto, detecta el suelo y desarma)."""
    global landed_cmd, abort_reason, t_land_msg
    landed_cmd, t_land_msg = True, time.monotonic()
    print(f"*** LAND: {why}", flush=True)
    for _ in range(3):
        fc.send_attitude(0, 0, thrust=0.5 - args.v_bajada / (2 * spd_dn))
    ok = fc.set_mode("LAND", timeout=1.5)
    print(f"*** modo ahora {fc.mode} ({'ok' if ok else 'NO CAMBIO A LAND: piloto, aterriza a mano'})", flush=True)
    if not ok:
        do_abort("no cambio a LAND")               # queda en ALT_HOLD; el piloto aterriza a mano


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
            alt_low = alt_f
            radio = float(np.hypot(e[0], e[1]))
            activo = sending or not args.fly            # en seco se muestra lo que haria
            if not activo or not (was_guided or not args.fly) or alt_ref is None:
                alt_ref, t_entry = alt_f, now            # (re)entrada: se parte de la altura actual
                alt_top = alt_f + args.max_over
            dt_ref = min(now - t_prev, 0.1) if t_prev else 0.0
            alt_ref = min(alt_ref, alt_f + 0.15)        # nunca pedir subir mas de 15 cm
            v_ref = 0.0
            # cerca del pad la imagen cubre menos: exigir mas centrado para seguir bajando
            radio_ok = min(args.radio_ok, max(0.04, 0.25 * alt_f))
            if now - t_entry < args.hold:
                fase = "CENTRAR"
            elif radio < radio_ok:
                fase = "BAJAR"
                v_ref = -args.v_bajada
                alt_ref = max(alt_ref - args.v_bajada * dt_ref, alt_f - 0.15, args.alt_final - 0.05)
            else:
                fase = "ESPERA-CENTRO"                  # descentrado: no baja hasta volver al centro
                alt_ref = max(alt_ref, alt_f - 0.05)
            err = alt_ref - alt_f
            dth = v_ref / (2 * spd_dn) + args.kz * err - args.kzd * (vz_f - v_ref)
            dth = max(-args.max_dthrust, min(args.max_dthrust, dth))
            thrust = 0.5 + dth
            if alt_f <= args.alt_final and now - t_entry >= args.hold:
                fase = "LAND"
            ir = []
            if abs(pitch_cmd) >= 0.3:
                ir.append(f"{'ADELANTE' if pitch_cmd < 0 else 'ATRAS'} {abs(pitch_cmd):.1f}deg")
            if abs(roll_cmd) >= 0.3:
                ir.append(f"{'DERECHA' if roll_cmd > 0 else 'IZQUIERDA'} {abs(roll_cmd):.1f}deg")
            if abs(dth) >= 0.02:
                ir.append("SUBIR" if dth > 0 else "BAJAR")
            lines = [f"ID {target} ({pxs[target]:.0f}px)  marcador: adelante={e[0]:+.2f} derecha={e[1]:+.2f} m",
                     f"{fase}  camara {alt_f:.2f} m (patas a {max(alt_f - args.alt_suelo, 0) * 100:.0f} cm; ref {alt_ref:.2f}, LAND a {args.alt_final:.2f})"
                     f"  vz {vz_f:+.2f}  radio {radio:.2f}/{radio_ok:.2f} m",
                     f"cmd roll {roll_cmd:+.1f}  pitch {pitch_cmd:+.1f}  thrust {thrust:.2f}",
                     "DRON VA: " + (" + ".join(ir) if ir else "QUIETO")]
        else:
            if now - last_seen > args.lost_timeout:
                xy.reset()
                t_alt = None
            e, roll_cmd, pitch_cmd, thrust = None, 0.0, 0.0, 0.5
            if fase != "-" and alt_low is not None and alt_low < args.alt_ciego and now - last_seen > args.lost_timeout:
                fase = "LAND"                           # tan bajo que el pad ya no cabe en la imagen
            lines = ["SIN MARCADOR: nivelado, altura por barometro", "piloto: listo para tomar el mando"]

        t_prev = now
        if not guided:
            landed_cmd = False
            if args.fly:
                fase = "-" if fc.mode != "LAND" else "LAND"
        # ---- protecciones (solo mientras el script tiene el mando) ----
        if sending:
            reason = None
            if not was_guided:          # recien entrado a GUIDED: exigir buenas condiciones
                if target is None:
                    reason = "entro a GUIDED sin ver el marcador"
                elif not (args.alt_min_entrada <= alt_f <= args.alt_max):
                    reason = f"entro a GUIDED a {alt_f:.2f} m, fuera de [{args.alt_min_entrada:.2f}, {args.alt_max:.2f}]"
            if reason is None and att_age > 0.5:
                reason = f"actitud de la Pixhawk vieja ({att_age:.1f} s): enlace"
            if reason is None and max(abs(math.degrees(r_now)), abs(math.degrees(p_now))) > args.max_tilt:
                reason = f"inclinacion {math.degrees(r_now):+.0f}/{math.degrees(p_now):+.0f} deg"
            if reason is None and fase != "LAND" and now - last_seen > args.lost_abort:
                reason = f"marcador perdido {now - last_seen:.1f} s"
            if reason is None and target is not None and alt_f > alt_top:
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
            elif fase == "LAND" and not landed_cmd:
                do_land(f"camara a {alt_low:.2f} m del pad" + ("" if target is not None else " (pad fuera de imagen)"))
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
                      fc.mode, int(fc.armed), int(sending), fc.battery_v or "",
                      f"{alt_ref:.3f}" if alt_ref is not None else "", fase])

        if abort_reason:
            st = f"ABORTADO ({abort_reason})"
        elif fc.mode == "LAND":
            st = "LAND: la Pixhawk aterriza y desarma" if fc.armed else "ATERRIZADO - perilla a la izquierda (STABILIZE)"
        elif last_abort and now - t_last_abort < 8 and not sending:
            st = f"ABORTADO ({last_abort}) - perilla al centro y otra vez a la derecha para reintentar"
        else:
            st = "MANDANDO" if sending else ("esperando GUIDED_NOGPS (CH5 a la derecha)" if args.fly else
                                              "PRUEBA EN SECO" + (" - AQUI PONDRIA LAND" if fase == "LAND" else ""))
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
