#!/usr/bin/env python3
"""Aterrizaje sobre el pad ArUco: baja centrado con la camara y termina en modo LAND.

Basado en hover_1m.py (mismo control X-Y y mismas protecciones). NUNCA arma ni despega. El piloto:
  1. Despega a mano y deja el dron encima del pad, entre --alt-min-entrada y --alt-max m.
  2. Gira la perilla CH5 TODA a la derecha (GUIDED_NOGPS): el script toma el control.
  3. Para recuperar el mando en cualquier momento: perilla a la izquierda (STABILIZE) o al centro.

Fases mientras esta en GUIDED_NOGPS (logica en aterrizaje_logic.py, probada en sim_aterrizaje.py):
  CENTRAR      0.5 s al entrar, hasta estar a menos de 20 cm del pad.
  BAJAR        baja rapido (--v-bajada, 0.35 m/s) hasta --alt-seguir (0.40 m); frena si se descentra.
  SEGUIR       a 0.40 m sigue al pad con ganancias mas altas (desde --alt-cerca, 0.48 m) y estimando su movimiento. Pasa a FINAL
               solo tras --t-seguro s seguidos con error < --r-seguro y vel. relativa < --v-seguro.
  FINAL        baja a --v-final sin dejar de seguir al pad (ID 1 y luego ID 2). Si el pad se aleja
               del centro mas de 0.30*altura o se pierde, NO aterriza: sube y vuelve a SEGUIR.
  REENGANCHAR  sube a --alt-seguir para volver a ver el pad.
  TOQUE        con el lente a <= --alt-final (0.15 m), viendo el pad, error < 5 cm y vel. relativa
               < 0.25 m/s (o si el pad sale de la imagen ya debajo de --alt-ciego estando centrado) se
               compromete: baja a --v-toque (0.20 m/s) hasta apoyarse. La bajada final frena de
               --v-final a --v-toque entre --alt-frenar (0.30 m) y --alt-final.
  LAND         al apoyarse (lente a ~0.06-0.08 m) o al agotarse el tiempo calculado: la Pixhawk
               detecta el suelo y DESARMA sola. Antes LAND se ponia a 0.15 m y caia a ~0.5 m/s.
  Sin pad: sigue 0.6 s hacia donde lo vio y sube hasta 2 s para volver a verlo; si pasa
  --lost-abort (2.5 s) sin verlo, aborta a ALT_HOLD.
  Despues de LAND: perilla a la izquierda (STABILIZE) antes de volver a armar.

ABORTO a ALT_HOLD (igual que hover_1m): entra sin ver el pad o fuera de altura, sube de mas,
inclinacion > --max-tilt, pad perdido > --lost-abort s estando alto, enlace viejo, bateria baja.
Para reintentar: perilla al centro y otra vez a la derecha. Gas AL CENTRO mientras esta en GUIDED.

Uso:
  Prueba en seco (no manda nada, no cambia modos):  python3 aterrizar.py
  Vuelo:                                             python3 aterrizar.py --fly
  Plataforma que oscila en Z (0.126 Hz, +/-6 cm, calibrada 2026-11-19): agregar --modo osc
     (aterrizaje_osc_logic.py: estima la oscilacion, suma la velocidad del pad en Z y arranca la bajada
     final cuando al tocar el pad no vaya subiendo; no baja si la oscilacion medida pasa --osc-amp-max).
     Conviene mantener el dron ~10 s quieto sobre el pad (ALT_HOLD) antes de pasar a GUIDED: el estimador
     ya corre y llega listo.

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
from aterrizaje_logic import Aterrizador, Cfg  # noqa: E402
from pad_multi import PadPose, load_layout  # noqa: E402
from registro_logic import CfgReg, Registrador  # noqa: E402
from aterrizaje_osc_logic import AterrizadorOsc, CfgOsc  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--fly", action="store_true", help="mandar comandos mientras el modo sea GUIDED_NOGPS")
p.add_argument("--alt-max", type=float, default=1.8, help="altura maxima de la camara sobre el pad para entrar (m)")
p.add_argument("--alt-final", type=float, default=0.15,
               help="altura de la camara a la que pasa a LAND (m). Posado en el pad la camara queda a 0.057 m")
p.add_argument("--alt-seguir", type=float, default=0.40, help="altura a la que se queda siguiendo al pad hasta estar seguro (m)")
p.add_argument("--alt-cerca", type=float, default=0.48,
               help="debajo de esta altura usa las ganancias de seguimiento (m); 8 cm arriba de --alt-seguir para que no alterne entre ganancias")
p.add_argument("--v-final", type=float, default=0.18, help="velocidad de la bajada final, ya seguro (m/s)")
p.add_argument("--v-toque", type=float, default=0.15, help="velocidad con la que llega al pad (m/s); mas bajo = mas suave pero mas tiempo a ciegas")
p.add_argument("--alt-frenar", type=float, default=0.30, help="altura donde la bajada final empieza a frenar hacia --v-toque (m)")
p.add_argument("--r-seguro", type=float, default=0.06, help="error maximo para considerarse seguro (m)")
p.add_argument("--v-seguro", type=float, default=0.15, help="velocidad relativa maxima para considerarse seguro (m/s)")
p.add_argument("--t-seguro", type=float, default=0.5, help="tiempo seguido cumpliendo lo anterior antes de la bajada final (s)")
p.add_argument("--kp-cerca", type=float, default=2.5, help="kp por debajo de --alt-cerca")
p.add_argument("--kd-cerca", type=float, default=2.0, help="kd por debajo de --alt-cerca")
p.add_argument("--max-deg-cerca", type=float, default=10.0, help="limite de inclinacion por debajo de --alt-cerca (deg)")
p.add_argument("--modo", choices=["aterrizar", "osc", "registrar"], default="aterrizar",
               help="osc = aterriza sobre la plataforma que oscila en Z (aterrizaje_osc_logic.py); "
                    "registrar = vuelo de datos sobre la plataforma que oscila: hover + escalones verticales, NO aterriza")
p.add_argument("--layout", default=os.path.expanduser("~/mav/pad_layout.json"),
               help="posiciones de los ArUcos (calibrar_pad.py). La calibracion vigente es la del 2026-11-19")
p.add_argument("--sin-zff", action="store_true", help="modo osc: sin feedforward de la velocidad del pad en Z")
p.add_argument("--osc-amp-max", type=float, default=0.20, help="modo osc: no baja si la oscilacion medida pasa esto (m)")
p.add_argument("--t-espera-max", type=float, default=3.0, help="modo osc: s maximos esperando (a alt-seguir) la fase del pad para que no vaya subiendo al tocar; 0 = no espera")
p.add_argument("--t-hover", type=float, default=30.0, help="modo registrar: segundos del primer hover")
p.add_argument("--v-esc", type=float, default=0.25, help="modo registrar: velocidad de los escalones verticales (m/s)")
p.add_argument("--n-ciclos", type=int, default=3, help="modo registrar: ciclos de escalones (subir/bajar)")
p.add_argument("--sin-anillo", action="store_true", help="ignorar pad_layout.json y usar solo los IDs 1 y 2 como antes")
p.add_argument("--sin-ff", action="store_true", help="apagar el seguimiento con estimacion del movimiento del pad (PD puro)")
p.add_argument("--alt-suelo", type=float, default=0.057, help="altura de la camara con el dron posado en el pad (m), medida 2026-11-12")
p.add_argument("--alt-min-entrada", type=float, default=0.5, help="altura minima de la camara para entrar a GUIDED (m)")
p.add_argument("--alt-ciego", type=float, default=0.20,
               help="en la bajada final, si el pad sale de la imagen por debajo de esto habiendolo visto centrado, pasa a LAND (m)")
p.add_argument("--v-bajada", type=float, default=0.35, help="velocidad de bajada (m/s)")
p.add_argument("--radio-ok", type=float, default=0.12, help="solo baja si el error horizontal es menor (m)")
p.add_argument("--hold", type=float, default=0.5, help="segundos centrando antes de empezar a bajar")
p.add_argument("--cam-yaw", type=float, default=180.0,
               help="giro de la camara respecto a la nariz (deg). 180 medido en vuelo el 2026-11-11 (con 0 la inclinacion movia el pad 2x la altura por rad: signos invertidos)")
p.add_argument("--kp", type=float, default=2.0, help="1/s^2 (vuelo 2026-11-11: con 1.0 no alcanzaba a frenar la deriva)")
p.add_argument("--kd", type=float, default=1.5, help="1/s")
p.add_argument("--max-deg", type=float, default=7.0, help="limite de roll/pitch (deg)")
p.add_argument("--kz", type=float, default=0.10, help="thrust por metro de error de altura (0.10 usado en el vuelo del 2026-11-12)")
p.add_argument("--kzd", type=float, default=0.05, help="amortiguamiento vertical (thrust por m/s)")
p.add_argument("--max-dthrust", type=float, default=0.15, help="limite de thrust alrededor de 0.5")
p.add_argument("--lost-timeout", type=float, default=0.3)
p.add_argument("--camera", type=int, default=0)
p.add_argument("--calib", default=os.path.expanduser("~/aruco/calib.npz"))
p.add_argument("--marker", action="append", default=[], help="ID:lado_m (default 1:0.18 y 2:0.02, como dice la hoja del pad)")
p.add_argument("--min-px", type=float, default=20.0, help="ignorar marcadores de lado menor (px): poco precisos")
p.add_argument("--max-over", type=float, default=0.5, help="abortar si sube esto por encima de la altura de entrada (m)")
p.add_argument("--max-vz", type=float, default=0.6, help="abortar si sube mas rapido que esto (m/s) por 0.4 s")
p.add_argument("--max-tilt", type=float, default=15.0, help="abortar si roll o pitch medidos pasan esto (deg)")
p.add_argument("--lost-abort", type=float, default=2.5, help="abortar si pierde el marcador mas de esto (s)")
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
# pad con anillo (IDs 10-17): si existe ~/mav/pad_layout.json (calibrar_pad.py) se juntan todos los marcadores
_layout = None if args.sin_anillo else load_layout(args.layout)
if _layout:
    _c10 = _layout[10].mean(0)[:2] * 1000 if 10 in _layout else None
    print(f"layout {args.layout}: IDs {sorted(_layout)}"
          + (f"  ID 10 en ({_c10[0]:+.0f}, {_c10[1]:+.0f}) mm (calibracion 2026-11-19: (-116, +120))" if _c10 is not None else ""), flush=True)
elif not args.sin_anillo:
    print(f"*** OJO: no existe {args.layout}: solo IDs 1 y 2 (copia pad_layout_20261119.json ahi)", flush=True)
padpose = PadPose(K, dist, _layout, min_px=args.min_px) if _layout else None
t_vista = 0.0
n_marc = 0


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
G = 9.81
cfg_kw = dict(kp=args.kp, kd=args.kd, max_deg=args.max_deg, kp_cerca=args.kp_cerca, kd_cerca=args.kd_cerca,
          max_deg_cerca=args.max_deg_cerca, kz=args.kz, kzd=args.kzd, max_dthrust=args.max_dthrust,
          spd_dn=spd_dn, spd_up=fc.get_param("WP_SPD_UP") or 2.5, v_bajada=args.v_bajada, v_final=args.v_final,
          alt_seguir=args.alt_seguir, alt_cerca=args.alt_cerca, v_toque=args.v_toque, alt_frenar=args.alt_frenar,
          alt_suelo=args.alt_suelo, alt_final=args.alt_final, alt_ciego=args.alt_ciego, hold=args.hold,
          r_seguro=args.r_seguro, v_seguro=args.v_seguro, t_seguro=args.t_seguro, ff=0.0 if args.sin_ff else 1.0)
cfg = Cfg(**cfg_kw)
at = Aterrizador(cfg, xy)
if args.modo == "osc":                 # plataforma que oscila en Z: mismo aterrizaje + estimador y ff en Z
    cfg = CfgOsc(**cfg_kw, zff=0.0 if args.sin_zff else 1.0, osc_amp_max=args.osc_amp_max, t_espera_max=args.t_espera_max)
    at = AterrizadorOsc(cfg, xy)
if args.modo == "registrar":            # vuelo de datos: mas margen en las protecciones que usan altura relativa
    args.alt_min_entrada = max(args.alt_min_entrada, 1.0)
    args.max_over = max(args.max_over, 1.0)
    args.max_vz = max(args.max_vz, 1.5)         # el pad bajando + un escalon de subida parece "subir rapido"
    at = Registrador(CfgReg(t_hover1=args.t_hover, v_esc=args.v_esc, n_ciclos=args.n_ciclos, spd_dn=spd_dn,
                            spd_up=cfg.spd_up, alt_max=args.alt_max), xy)
LOG_EXTRA = tuple(getattr(at, "LOG_EXTRA", ()))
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
              "roll", "pitch", "mode", "armed", "sending", "bat_v", "alt_ref", "fase", "vrel", "aff_fwd", "aff_right", "n_marc", "fc_climb", *LOG_EXTRA])
print(f"{'VUELO (--fly)' if args.fly else 'PRUEBA EN SECO: no se manda nada'}  {'REGISTRO (no aterriza) | ' if args.modo == 'registrar' else ''}{'PLATAFORMA QUE OSCILA EN Z | ' if args.modo == 'osc' else ''}ATERRIZAJE: baja a {args.v_bajada:.2f} m/s, LAND a {args.alt_final:.2f} m"
      f"  cam_yaw {args.cam_yaw:.0f}  pad: {('anillo ' + str(sorted(_layout))) if _layout else 'solo ID 1 y 2'}  WP_SPD_DN {spd_dn}  LAND_SPEED {land_spd}  | log {log_path}", flush=True)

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
land_req, land_why, t_land_req, at_listo = False, "", -9.0, False
radio = radio_ok = dth = 0.0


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
        hacer_vista = now - t_vista >= 0.08          # el video va a 12 fps: no dibujar en cada cuadro
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR) if hacer_vista else None
        tvecs, pxs, rots = {}, {}, {}
        if ids is not None:
            if hacer_vista:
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

        n_marc = 0
        if padpose is not None:                 # centro del pad con todos los marcadores visibles
            est = padpose.estimate(corners, ids, r_now, p_now, args.cam_yaw)
            if est is not None:
                target, tvecs[99], n_marc = 99, est[0], len(est[2])
                pxs[99] = float(n_marc)
                ids_usados = est[2]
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
            en_mando = sending or not args.fly          # en seco se muestra lo que haria
            if not en_mando or (args.fly and not was_guided) or not at_listo:
                at.reset(now, alt_f)                    # (re)entrada: se parte de la altura actual
                alt_top = alt_f + args.max_over
                at_listo = True
            if hasattr(at, "mandando"):
                at.mandando = sending                   # el modelo de Z del dron solo integra lo que de verdad se manda
            a_dron = None if args.sin_ff else (-G * math.tan(p_now), G * math.tan(r_now))
            roll_cmd, pitch_cmd, thrust, land_req, land_why = at.update(now, e[:2], alt_f, vz_f, a_dron=a_dron)
            fase, alt_ref, radio, radio_ok, dth = at.fase, at.alt_ref, at.radio, at.r_lim, thrust - 0.5
            if land_req:
                t_land_req = now
            ir = []
            if abs(pitch_cmd) >= 0.3:
                ir.append(f"{'ADELANTE' if pitch_cmd < 0 else 'ATRAS'} {abs(pitch_cmd):.1f}deg")
            if abs(roll_cmd) >= 0.3:
                ir.append(f"{'DERECHA' if roll_cmd > 0 else 'IZQUIERDA'} {abs(roll_cmd):.1f}deg")
            if abs(dth) >= 0.02:
                ir.append("SUBIR" if dth > 0 else "BAJAR")
            lines = [(f"PAD con {n_marc} marcadores {ids_usados}" if target == 99 else f"ID {target} ({pxs[target]:.0f}px)")
                     + f"  centro: adelante={e[0]:+.2f} derecha={e[1]:+.2f} m",
                     f"{fase}  camara {alt_f:.2f} m (patas a {max(alt_f - args.alt_suelo, 0) * 100:.0f} cm; ref {alt_ref:.2f}, LAND a {args.alt_final:.2f})"
                     f"  vz {vz_f:+.2f}  radio {radio:.2f}/{radio_ok:.2f} m  vel rel {at.vrel:.2f} m/s",
                     f"cmd roll {roll_cmd:+.1f}  pitch {pitch_cmd:+.1f}  thrust {thrust:.2f}",
                     "DRON VA: " + (" + ".join(ir) if ir else "QUIETO")]
            if hasattr(at, "texto"):
                lines.append(at.texto())
        else:
            if now - last_seen > args.lost_timeout:
                xy.reset()
                t_alt = None
            e, roll_cmd, pitch_cmd, thrust = None, 0.0, 0.0, 0.5
            lines = ["SIN MARCADOR: nivelado, altura por barometro", "piloto: listo para tomar el mando"]
            if hasattr(at, "mandando"):
                at.mandando = sending
            if at_listo and (sending or not args.fly):  # sigue hacia donde lo vio y sube para volver a verlo
                roll_cmd, pitch_cmd, thrust, land_req, land_why = at.update(now, None, 0.0, 0.0)
                fase = at.fase
                if land_req:
                    t_land_req = now
                lines = [f"SIN MARCADOR ({now - last_seen:.1f} s)  {fase}: " + ("sube para volver a verlo" if thrust > 0.5 else "mantiene altura"),
                         f"cmd roll {roll_cmd:+.1f}  pitch {pitch_cmd:+.1f}  thrust {thrust:.2f}"]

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
            elif land_req and not landed_cmd:
                do_land(land_why)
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
                      f"{alt_ref:.3f}" if alt_ref is not None else "", fase,
                      f"{at.vrel:.3f}" if target is not None else "",
                      *(f"{v:.3f}" for v in (at.a_ff if target is not None else (np.nan, np.nan))), n_marc,
                      f"{fc.vfr.climb:.3f}" if getattr(fc, "vfr", None) is not None else "",
                      *(getattr(at, "log_extra", ()) if LOG_EXTRA else ())])

        if abort_reason:
            st = f"ABORTADO ({abort_reason})"
        elif fc.mode == "LAND":
            st = "LAND: la Pixhawk aterriza y desarma" if fc.armed else "ATERRIZADO - perilla a la izquierda (STABILIZE)"
        elif last_abort and now - t_last_abort < 8 and not sending:
            st = f"ABORTADO ({last_abort}) - perilla al centro y otra vez a la derecha para reintentar"
        else:
            st = "MANDANDO" if sending else ("esperando GUIDED_NOGPS (CH5 a la derecha)" if args.fly else
                                              "PRUEBA EN SECO" + (" - AQUI PONDRIA LAND" if now - t_land_req < 1.0 else ""))
        bat = fc.battery_v
        if hacer_vista:
            t_vista = now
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
