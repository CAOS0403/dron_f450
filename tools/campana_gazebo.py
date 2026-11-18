#!/usr/bin/env python3
r"""
Campana automatica en Gazebo + SITL con el F450 (16 nov 2026).

Lanza (en tmux, cada proceso con su salida a archivo) Gazebo sin ventana con el mundo
plataforma_f450.sdf, oscilar_plataforma.py y SITL; comprueba que SITL tiene los parametros
del F450 (los fija si no) y repite N intentos de aterrizaje:

  1. "piloto" (pymavlink en tcp:5760): si el dron esta desarmado, GUIDED, arma y despega;
     lo lleva sobre el centro del pad y lo sostiene ahi hasta que este centrado. El piloto
     ve la plataforma: usa la verdad de Gazebo (pose de la mesa X-Y). EL CONTROL NO: el
     script de aterrizaje solo usa la camara y la telemetria, como en el dron real.
  2. palanca de aceleracion al centro (RC 3 = 1500, para el ALT_HOLD si se devuelve el
     control) y GUIDED_NOGPS: la orden de inicio, como el switch del radio.
  3. aterrizaje_pd_ff.py con todo lo medido en el F450 (--modelo f450, --fuente-z vz,
     --ruido/--retraso/--perdida/--perturbacion-f450), sin la frecuencia de la plataforma,
     --un-intento y --al-tocar desarmar. Su resumen.csv es el resultado.
  4. si devolvio el control (ALT_HOLD) o lo cancelo, el piloto lo retoma en GUIDED.

Uso:
  python3 tools/campana_gazebo.py --nombre B4_z_0.2 --freq 0.2 --corridas 20
  python3 tools/campana_gazebo.py --nombre B4_zz_0.3 --freq 0.3 --xy zigzag --corridas 20
  python3 tools/campana_gazebo.py ... -- --sync-modo fase          # opciones extra del control
Logs: logs/<nombre>/ (resumen.csv, aterrizaje_*.csv, salida de cada intento y de los procesos).
Si se reinicia SITL hay que reiniciar Gazebo: la herramienta los lanza juntos y los cierra al
final (--dejar los deja corriendo).
"""
import argparse
import csv
import math
import os
import re
import subprocess
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = "/usr/bin/python3"
MUNDO = "plataforma_oscilatoria"            # nombre del <world> en plataforma_f450.sdf
CONTROL_F450 = ["--modelo", "f450", "--salida", "actitud", "--fuente-z", "vz", "--ruido-f450",
                "--retraso-f450", "--perdida-f450", "--perturbacion-f450", "--sync", "--tasa-min", "20", "--al-tocar", "desarmar", "--un-intento"]
GUIDED, GUIDED_NOGPS, ALT_HOLD = 4, 20, 2


def tmux(*args):
    return subprocess.run(["tmux", *args], capture_output=True, text=True)


def esperar(cond, timeout, paso=0.2):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(paso)
    return False


# --------------------------------------------------------------------------- verdad (piloto)
class Verdad:
    """Pose de la mesa X-Y y del dron en Gazebo, para que el 'piloto' centre el dron."""

    def __init__(self):
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.lock = threading.Lock()
        self.mesa = (0.0, 0.0, 0.0, 0.0)          # x (Este), y (Norte), vx, vy
        self.dron = None
        self.node = Node()

        def on_joint(m):
            js = {j.name: j for j in m.joint}
            if "mov_x" in js and "mov_y" in js:
                with self.lock:
                    self.mesa = (js["mov_x"].axis1.position, js["mov_y"].axis1.position,
                                 js["mov_x"].axis1.velocity, js["mov_y"].axis1.velocity)

        def on_pose(m):
            for p in m.pose:
                if p.name == "f450_downcam":
                    with self.lock:
                        self.dron = (p.position.x, p.position.y, p.position.z)
                    return
        self.node.subscribe(Model, "/plataforma/joint_state", on_joint)
        self.node.subscribe(Pose_V, f"/world/{MUNDO}/dynamic_pose/info", on_pose)

    def leer(self):
        with self.lock:
            return self.mesa, self.dron


# --------------------------------------------------------------------------- piloto (MAVLink)
class Piloto:
    def __init__(self, url="tcp:127.0.0.1:5760"):
        from pymavlink import mavutil
        self.mu = mavutil
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        if self.m.wait_heartbeat(timeout=60) is None:
            raise SystemExit("Sin HEARTBEAT de SITL en 5760")
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        self.estado = {"modo": None, "armado": False, "alt": None, "yaw": 0.0}
        self.params = {}
        self.textos = []
        self.lock = threading.Lock()
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while True:
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.2)
                continue
            if msg is None:
                continue
            t = msg.get_type()
            with self.lock:
                if t == "HEARTBEAT" and msg.type != self.mu.mavlink.MAV_TYPE_GCS:
                    self.estado["modo"] = msg.custom_mode
                    self.estado["armado"] = bool(msg.base_mode & self.mu.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif t == "LOCAL_POSITION_NED":
                    # altura en el marco de las consignas (origen = origen del mundo); la
                    # relative_alt se mide desde donde se armo (sobre la plataforma)
                    self.estado["alt"] = -msg.z
                elif t == "ATTITUDE":
                    self.estado["yaw"] = msg.yaw
                elif t == "PARAM_VALUE":
                    self.params[msg.param_id] = msg.param_value
                elif t == "STATUSTEXT":
                    self.textos.append(msg.text)

    def __getitem__(self, k):
        with self.lock:
            return self.estado[k]

    def modo(self, num):
        self.m.mav.set_mode_send(self.m.target_system,
                                 self.mu.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num)

    def rc_acel(self, pwm):
        """Palanca de aceleracion (RC 3) por override; 0 = soltar."""
        v = [65535] * 8
        v[2] = pwm
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component, *v)

    def armar(self):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     self.mu.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

    def despegar(self, h):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     self.mu.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, h)

    def ir(self, n, e, alt, vn=0.0, ve=0.0):
        """Posicion local NED (origen = origen del mundo de Gazebo) con velocidad de avance y
        el rumbo actual (para que el dron no gire hacia el destino)."""
        mask = 0b100111000000          # usa posicion, velocidad y yaw; ignora aceleracion y yaw_rate
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            self.mu.mavlink.MAV_FRAME_LOCAL_NED, mask, n, e, -alt, vn, ve, 0.0, 0, 0, 0,
            self["yaw"], 0.0)

    def leer_param(self, nombre, timeout=3.0):
        with self.lock:
            self.params.pop(nombre, None)
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component,
                                           nombre.encode(), -1)
        esperar(lambda: nombre in self.params, timeout, 0.05)
        return self.params.get(nombre)

    def fijar_param(self, nombre, valor):
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, nombre.encode(),
                                  float(valor), self.mu.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.2)


def leer_parm(ruta):
    out = {}
    for linea in open(ruta):
        linea = linea.split("#")[0].strip()
        if linea:
            k, v = re.split(r"[\s,]+", linea)[:2]
            out[k] = float(v)
    return out


def verificar_parametros(pil, archivo, log):
    """Los 5 que sim_vehicle.py regresa a los del Iris (README 11.10) + el resto del archivo."""
    ref = leer_parm(archivo)
    clave = ["MOT_PWM_MIN", "MOT_PWM_MAX", "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "MOT_THST_HOVER"]
    distintos = []
    for k in clave + [k for k in ref if k not in clave]:
        v = pil.leer_param(k)
        if v is None or abs(v - ref[k]) > 1e-4 * max(1.0, abs(ref[k])):
            if k == "MOT_THST_HOVER" and v is not None and abs(v - ref[k]) < 0.06:
                continue                    # se aprende en vuelo (MOT_HOVER_LEARN 2)
            distintos.append((k, v, ref[k]))
    for k, v, r in distintos:
        pil.fijar_param(k, r)
    txt = ", ".join(f"{k} {v}->{r:g}" for k, v, r in distintos) or "ninguno"
    vals = {k: pil.leer_param(k) for k in clave}
    msg = (f"Parametros F450 en SITL ({len(ref)} del archivo): corregidos: {txt}. "
           + ", ".join(f"{k} {v:g}" for k, v in vals.items() if v is not None))
    print(msg, flush=True)
    log.write(msg + "\n")
    return vals


# --------------------------------------------------------------------------- sesion
def lanzar_sesion(a, dir_out):
    tmux("kill-session", "-t", a.sesion)
    tmux("new-session", "-d", "-s", a.sesion, "-n", "gz", "-x", "200", "-y", "50")
    tmux("send-keys", "-t", f"{a.sesion}:gz",
         f"cd {RAIZ} && gz sim -v3 -s -r --headless-rendering plataforma_f450.sdf "
         f"> {dir_out}/gz.log 2>&1", "Enter")
    time.sleep(12)
    osc = f"{PY} -u scripts/oscilar_plataforma.py --freq {a.freq}"
    if a.amp is not None:
        osc += f" --amp {a.amp}"
    if a.xy:
        osc += f" --xy {a.xy} --xy-retraso {a.xy_retraso}"
    tmux("new-window", "-t", a.sesion, "-n", "osc")
    tmux("send-keys", "-t", f"{a.sesion}:osc", f"cd {RAIZ} && {osc} > {dir_out}/osc.log 2>&1", "Enter")
    tmux("new-window", "-t", a.sesion, "-n", "sitl")
    tmux("send-keys", "-t", f"{a.sesion}:sitl",
         f"cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -N "
         f"--no-mavproxy > {dir_out}/sitl.log 2>&1", "Enter")
    time.sleep(25)


def cerrar_sesion(a):
    for ventana in ("osc", "sitl", "gz"):
        tmux("send-keys", "-t", f"{a.sesion}:{ventana}", "C-c", "")
    time.sleep(3)
    for patron in (r"/build/sitl/bin/arducopter", r"^xterm -iconic"):
        r = subprocess.run(["pgrep", "-f", patron], capture_output=True, text=True)
        for pid in r.stdout.split():
            subprocess.run(["kill", pid])
    tmux("kill-session", "-t", a.sesion)


# --------------------------------------------------------------------------- una corrida
def centrar(pil, ver, alt, tol, t_max, log):
    """Lleva el dron sobre el pad (siguiendo la mesa X-Y) y espera a que este centrado 1 s."""
    t0 = time.time()
    t_ok = None
    while time.time() - t0 < t_max:
        (mx, my, mvx, mvy), dron = ver.leer()
        pil.ir(my, mx, alt, mvy, mvx)            # NED: N = y de Gazebo, E = x
        if dron is not None:
            e = math.hypot(dron[0] - mx, dron[1] - my)
            dz = abs((pil["alt"] or 0.0) - alt)
            if e < tol and dz < 0.15:
                t_ok = t_ok or time.time()
                if time.time() - t_ok > 1.0:
                    return e
            else:
                t_ok = None
        time.sleep(0.1)
    (mx, my, _, _), dron = ver.leer()
    log.write(f"  no se pudo centrar el dron: mesa ({mx:+.2f}, {my:+.2f}), dron {dron}, modo {pil['modo']}, "
              f"armado {pil['armado']}, altura local {pil['alt']}\n")
    return None


def preparar_vuelo(pil, a, log):
    """GUIDED, armado y en el aire (despega desde la plataforma si quedo apoyado)."""
    if pil["modo"] != GUIDED:
        pil.modo(GUIDED)
        esperar(lambda: pil["modo"] == GUIDED, 10)
    if not pil["armado"]:
        pil.rc_acel(1000)
        for _ in range(10):
            pil.armar()
            if esperar(lambda: pil["armado"], 3):
                break
        if not pil["armado"]:
            log.write("  no armo: " + "; ".join(pil.textos[-5:]) + "\n")
            return False
        pil.despegar(a.alt_piloto)
        esperar(lambda: (pil["alt"] or 0) > a.alt_piloto - 0.3, 40)
    pil.rc_acel(1500)
    return True


def una_corrida(k, a, extra, pil, ver, dir_out, log):
    if not preparar_vuelo(pil, a, log):
        return "sin_vuelo"
    # el control arranca antes de la activacion (como en el dron: el script espera)
    salida = open(os.path.join(dir_out, f"intento_{k:02d}.txt"), "w")
    control = [x for x in CONTROL_F450 if not (a.sin_perturbacion and x == "--perturbacion-f450")]
    cmd = [PY, "-u", os.path.join(RAIZ, "scripts", "aterrizaje_pd_ff.py"), *control, *extra,
           "--logdir", dir_out, "--etiqueta", a.nombre]
    proc = subprocess.Popen(cmd, stdout=salida, stderr=subprocess.STDOUT, cwd=RAIZ)

    def listo():
        try:
            return "Esperando dron ARMADO" in open(salida.name).read()
        except OSError:
            return False
    if not esperar(listo, 90):
        proc.kill()
        log.write(f"  {k}: el control no arranco (ver {salida.name})\n")
        return "sin_control"
    e = centrar(pil, ver, a.alt_piloto, a.tol_centrado, 120, log)
    if e is None:                                 # un reintento: GUIDED otra vez
        pil.modo(GUIDED)
        esperar(lambda: pil["modo"] == GUIDED, 5)
        e = centrar(pil, ver, a.alt_piloto, a.tol_centrado, 90, log)
    if e is None:
        proc.kill()
        return "sin_centrar"
    pil.rc_acel(1500)
    pil.modo(GUIDED_NOGPS)                        # orden de inicio
    try:
        proc.wait(timeout=a.timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        log.write(f"  {k}: el control no termino en {a.timeout} s\n")
    salida.close()
    # el piloto retoma el control si se devolvio o se cancelo
    if pil["armado"] and pil["modo"] != GUIDED:
        pil.modo(GUIDED)
        esperar(lambda: pil["modo"] == GUIDED, 5)
        pil.ir(*(lambda m: (m[1], m[0]))(ver.leer()[0][:2]), a.alt_piloto)
    return f"centrado a {e * 100:.0f} cm"


def _filas(d):
    f = os.path.join(d, "resumen.csv")
    return list(csv.DictReader(open(f))) if os.path.exists(f) else []


def correr_pareado(a, extra, pil, ver, dir_out, log):
    """Pares de corridas validas con la misma semilla; reanudable (cuenta las filas hechas)."""
    variantes = []
    for v in a.pareado:
        nombre, _, opciones = v.partition("=")
        variantes.append((nombre, opciones.split()))
        os.makedirs(os.path.join(dir_out, nombre), exist_ok=True)
    for i in range(a.corridas):
        for nombre, opciones in variantes:
            d = os.path.join(dir_out, nombre)
            if len([r for r in _filas(d) if r["resultado"] != "NO_CORRIDO"]) > i:
                continue                      # ya hecha (reanudacion)
            sem = a.semilla_base + i
            for _ in range(a.intentos_max):
                n_antes = len(_filas(d))
                k = len([f for f in os.listdir(d) if f.startswith("intento_")])
                nota = una_corrida(k, a, [*extra, *opciones, "--semilla", str(sem)], pil, ver, d, log)
                filas = _filas(d)
                fila = filas[-1] if len(filas) > n_antes else {"resultado": "NO_CORRIDO"}
                txt = (f"[{time.strftime('%H:%M:%S')}] {a.nombre} par {i + 1}/{a.corridas} {nombre} "
                       f"semilla {sem}: {fila.get('resultado', '-')} e_xy {fila.get('e_xy_real', '-')} "
                       f"v_rel {fila.get('v_rel_real', '-')} t {fila.get('t_aterrizaje', '-')} ({nota})")
                print(txt, flush=True)
                log.write(txt + "\n")
                log.flush()
                if len(filas) > n_antes:
                    break
                if nota in ("sin_vuelo", "sin_centrar"):
                    # el dron quedo fuera de la plataforma o inclinado (Arm: Leaning): solo se
                    # recupera relanzando Gazebo y SITL; el lanzador vuelve a llamar (reanudable)
                    log.write("  sesion terminada para relanzar Gazebo y SITL\n")
                    return


def main():
    extra = []
    argv = sys.argv[1:]
    if "--" in argv:
        i = argv.index("--")
        argv, extra = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", required=True)
    ap.add_argument("--freq", type=float, required=True, help="frecuencia de la PLATAFORMA (el control no la recibe)")
    ap.add_argument("--amp", type=float, default=None)
    ap.add_argument("--xy", choices=("zigzag",), default=None)
    ap.add_argument("--xy-retraso", type=float, default=0.0)
    ap.add_argument("--corridas", type=int, default=3)
    ap.add_argument("--alt-piloto", type=float, default=1.6,
                    help="altura (sobre el origen) a la que el piloto centra el dron [m]")
    ap.add_argument("--tol-centrado", type=float, default=0.08)
    ap.add_argument("--timeout", type=float, default=420.0, help="s de reloj de pared por intento")
    ap.add_argument("--sesion", default="b4")
    ap.add_argument("--sin-perturbacion", action="store_true",
                    help="SOLO DIAGNOSTICO (no cuenta para la campana): sin --perturbacion-f450")
    ap.add_argument("--sin-lanzar", action="store_true", help="Gazebo, oscilador y SITL ya corren")
    ap.add_argument("--dejar", action="store_true", help="no cerrar Gazebo/SITL al final")
    ap.add_argument("--pareado", nargs="+", metavar="NOMBRE=OPCIONES", default=None,
                    help="comparacion pareada (18 nov 2026): alterna las variantes en la misma sesion "
                         "y le da a la i-esima corrida valida de cada una la misma --semilla, p. ej. "
                         "--pareado 'rxy1=--r-xy-escala 1' 'rxy2=--r-xy-escala 2'. --corridas = pares")
    ap.add_argument("--semilla-base", type=int, default=100)
    ap.add_argument("--intentos-max", type=int, default=4,
                    help="con --pareado: intentos por corrida valida (los que no llegan a correr se repiten)")
    a = ap.parse_args(argv)
    if "--freq" in extra:
        raise SystemExit("No le pases --freq al control: no conoce la frecuencia de la plataforma.")
    dir_out = os.path.join(RAIZ, "logs", a.nombre)
    os.makedirs(dir_out, exist_ok=True)
    if a.pareado and all(
            len([r for r in _filas(os.path.join(dir_out, v.partition("=")[0]))
                 if r["resultado"] != "NO_CORRIDO"]) >= a.corridas for v in a.pareado):
        print(f"{a.nombre}: los {a.corridas} pares ya estan hechos")
        return
    log = open(os.path.join(dir_out, "campana.txt"), "a")
    log.write(f"\n=== {time.strftime('%Y-%m-%d %H:%M:%S')} {' '.join(sys.argv)}\n")
    if not a.sin_lanzar:
        lanzar_sesion(a, dir_out)
    try:
        ver = Verdad()
        pil = Piloto()
        esperar(lambda: pil["modo"] is not None, 20)
        verificar_parametros(pil, os.path.join(RAIZ, "sitl", "f450_sitl.parm"), log)
        # el EKF necesita unos segundos tras arrancar
        esperar(lambda: any("EKF3 IMU0 is using GPS" in x or "origin set" in x for x in pil.textos), 60)
        # al reanudar una campana interrumpida, los intentos siguen la numeracion (no se
        # sobrescribe la salida de los que ya terminaron)
        if a.pareado:
            correr_pareado(a, extra, pil, ver, dir_out, log)
            return
        k0 = len([f for f in os.listdir(dir_out) if f.startswith("intento_")])
        for k in range(k0, k0 + a.corridas):
            n_antes = len(list(csv.DictReader(open(os.path.join(dir_out, "resumen.csv"))))) \
                if os.path.exists(os.path.join(dir_out, "resumen.csv")) else 0
            nota = una_corrida(k, a, extra, pil, ver, dir_out, log)
            filas = list(csv.DictReader(open(os.path.join(dir_out, "resumen.csv")))) \
                if os.path.exists(os.path.join(dir_out, "resumen.csv")) else []
            # sin fila nueva, el intento no llego a correr (no se muestra la anterior)
            fila = filas[-1] if len(filas) > n_antes else {"resultado": "NO_CORRIDO"}
            txt = (f"[{time.strftime('%H:%M:%S')}] {a.nombre} intento {k + 1} ({k - k0 + 1}/{a.corridas}): "
                   f"{fila.get('resultado', '-')} "
                   f"e_xy {fila.get('e_xy_real', '-')} v_rel {fila.get('v_rel_real', '-')} "
                   f"t {fila.get('t_aterrizaje', '-')} ({nota})")
            print(txt, flush=True)
            log.write(txt + "\n")
            log.flush()
    finally:
        if not a.dejar and not a.sin_lanzar:
            cerrar_sesion(a)


if __name__ == "__main__":
    main()
