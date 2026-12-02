#!/usr/bin/env python3
"""
Grabador de vuelo del F450 (Raspberry Pi 5 + Pixhawk 1, ArduCopter 4.7.1).

Graba por MAVLink, a 50 Hz, lo que hace falta para identificar el dron mientras el
equipo lo vuela a mano con el radio (ALT_HOLD o STABILIZE), sin computadora conectada.
El log del Pixhawk guarda la actitud a 10 Hz (LOG_BITMASK = 180222); esto no.

SOLO LECTURA. Lo unico que envia al Pixhawk es:
  - COMMAND_LONG con MAV_CMD_SET_MESSAGE_INTERVAL (pedir tasas, cada 2 s),
  - PARAM_REQUEST_READ (leer parametros).
Nunca arma, cambia de modo, escribe parametros ni manda comandos de movimiento.

Conexion:
  - Por la salida de MAVProxy (--url, por defecto udpin:127.0.0.1:14553).
  - Si MAVProxy no corre, directo por USB (--serial; por defecto el Pixhawk en
    /dev/serial/by-id, o /dev/ttyACM0). Si MAVProxy arranca despues, suelta el USB.
  - Si se pierde el enlace (3 s sin mensajes), lo anota y se reconecta solo.

Archivos (una carpeta por sesion, nunca sobrescribe):
  datos/sesion_NNN/
    sesion.json         arranque: boot_id, uptime, argumentos, hora de la Pi (sin NTP: no fiable)
    parametros.json     cada lectura de parametros (al conectar y 5 s despues de cada desarme)
    eventos.csv         armado, desarmado, modo, STATUSTEXT, enlace, tasas cada 10 s, disco
    <MENSAJE>.csv       un CSV por tipo de mensaje del autopiloto, columnas fijas
    camara.csv          solo con --camara

Columnas comunes de cada CSV de mensaje:
  n          contador de filas de la sesion (todas las tablas comparten el contador)
  t_mono     time.monotonic() de la Pi al recibir el mensaje [s]
  tb_ms      tiempo del Pixhawk [ms desde su arranque]: time_boot_ms del mensaje, o
             time_usec/1000, o estimado con la relacion de relojes (ver tb_fuente)
  tb_fuente  msg | usec | est
  enlace     numero de conexion (sube en cada reconexion)
  seq        numero de secuencia MAVLink (para contar paquetes perdidos)
  despues:   todos los campos del mensaje con los nombres de pymavlink; los arreglos
             (p. ej. ATTITUDE_TARGET.q) se separan en q_0, q_1, ...

Uso:
  python3 grabador_vuelo.py                       # graba hasta Ctrl+C / SIGTERM
  python3 grabador_vuelo.py --prueba 30           # graba 30 s y muestra tasas, filas y CPU
  python3 grabador_vuelo.py --url udpin:127.0.0.1:14551 --prueba 60
  python3 grabador_vuelo.py --camara              # tambien la deteccion del pad (opcional)
"""
import argparse
import csv
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
mav = mavutil.mavlink

# --------------------------------------------------------------------------
# Que se pide y a que tasa [Hz]
# --------------------------------------------------------------------------
TASAS = {
    30: 50,    # ATTITUDE
    83: 50,    # ATTITUDE_TARGET
    33: 50,    # GLOBAL_POSITION_INT
    74: 50,    # VFR_HUD
    65: 50,    # RC_CHANNELS
    36: 50,    # SERVO_OUTPUT_RAW
    62: 50,    # NAV_CONTROLLER_OUTPUT
    26: 50,    # SCALED_IMU
    29: 20,    # SCALED_PRESSURE
    32: 20,    # LOCAL_POSITION_NED (sin GPS no llega)
    241: 5,    # VIBRATION
    1: 5,      # SYS_STATUS
}
PARAMS = ["MOT_THST_HOVER", "MOT_HOVER_LEARN", "ATC_INPUT_TC", "ATC_ANG_RLL_P", "ATC_ANG_PIT_P",
          "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D",
          "ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D",
          "PSC_D_VEL_P", "PSC_D_ACC_P", "PSC_D_ACC_I", "WP_SPD_UP", "WP_SPD_DN",
          "GUID_OPTIONS", "LOG_BITMASK", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ", "EK3_ALT_M_NSE"]
NO_GRABAR = {"BAD_DATA", "UNKNOWN"}
PERIODO_PEDIR = 2.0      # s entre peticiones de SET_MESSAGE_INTERVAL
PERIODO_DISCO = 1.0      # s entre flush + fsync
PERIODO_TASAS = 10.0     # s entre resumenes de tasas en eventos.csv
SIN_ENLACE = 3.0         # s sin mensajes del autopiloto = enlace perdido
SIN_MAVPROXY = 10.0      # s sin MAVProxy antes de abrir el USB directo
ESPERA_HOVER = 5.0       # s despues del desarme para releer MOT_THST_HOVER
MODOS = dict(mavutil.mode_mapping_acm)      # numero -> nombre (ArduCopter)
HUECO = 0.2             # s sin llegar un mensaje de 50 Hz: se vuelve a pedir en el momento
                        # (MAVProxy reenvia con retraso irregular, p95 ~60 ms y max ~195 ms: menos daria falsos huecos)


def nombre_msg(msg_id):
    c = mav.mavlink_map.get(msg_id)
    return c.msgname if c else str(msg_id)


# --------------------------------------------------------------------------
# Archivos
# --------------------------------------------------------------------------
def nueva_sesion(base):
    """Crea datos/sesion_NNN con NNN = el mayor existente + 1. Nunca reutiliza una carpeta."""
    os.makedirs(base, exist_ok=True)
    while True:
        nums = [int(m.group(1)) for d in os.listdir(base)
                if (m := re.fullmatch(r"sesion_(\d+)", d))]
        ruta = os.path.join(base, f"sesion_{(max(nums) + 1) if nums else 1:03d}")
        try:
            os.makedirs(ruta)              # falla si ya existe: no se sobrescribe nada
            return ruta
        except FileExistsError:
            continue


def columnas(clase):
    """Columnas fijas de un tipo de mensaje: campos de pymavlink, arreglos separados."""
    largo = dict(zip(clase.ordered_fieldnames, clase.array_lengths))
    tipo = dict(zip(clase.fieldnames, clase.fieldtypes))
    cols, arreglos = [], {}
    for f in clase.fieldnames:
        n = largo.get(f, 0)
        if n and tipo[f] != "char":
            arreglos[f] = n
            cols += [f"{f}_{i}" for i in range(n)]
        else:
            cols.append(f)
    return cols, arreglos


class Tabla:
    COMUNES = ["n", "t_mono", "tb_ms", "tb_fuente", "enlace", "seq"]

    def __init__(self, ruta, clase):
        self.cols, self.arreglos = columnas(clase)
        self.campos = clase.fieldnames
        self.f = open(ruta, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.COMUNES + self.cols)
        self.sucio = True
        self.filas = 0

    def escribir(self, comunes, msg):
        fila = list(comunes)
        for f in self.campos:
            v = getattr(msg, f, "")
            if f in self.arreglos:
                v = list(v) if v is not None else []
                v = (v + [""] * self.arreglos[f])[:self.arreglos[f]]
                fila += v
            else:
                if isinstance(v, float):
                    v = repr(v)
                elif isinstance(v, (bytes, bytearray)):
                    v = v.decode(errors="replace")
                fila.append(v)
        self.w.writerow(fila)
        self.sucio = True
        self.filas += 1

    def guardar(self):
        if self.sucio:
            self.f.flush()
            os.fsync(self.f.fileno())
            self.sucio = False

    def cerrar(self):
        try:
            self.guardar()
        finally:
            self.f.close()


class Eventos:
    def __init__(self, ruta):
        self.f = open(ruta, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["n", "t_mono", "tb_ms_est", "evento", "detalle"])
        self.sucio = True

    def anotar(self, n, t, tb, evento, detalle=""):
        self.w.writerow([n, f"{t:.6f}", "" if tb is None else int(tb), evento, detalle])
        self.sucio = True
        print(f"[{t:10.3f}] {evento}: {detalle}", flush=True)

    def guardar(self):
        if self.sucio:
            self.f.flush()
            os.fsync(self.f.fileno())
            self.sucio = False

    def cerrar(self):
        try:
            self.guardar()
        finally:
            self.f.close()


def json_atomico(ruta, datos):
    tmp = ruta + ".tmp"
    with open(tmp, "w") as f:
        json.dump(datos, f, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, ruta)


def leer(ruta, defecto=""):
    try:
        with open(ruta) as f:
            return f.read().strip()
    except OSError:
        return defecto


# --------------------------------------------------------------------------
# Relacion de relojes Pi <-> Pixhawk (para mensajes sin time_boot_ms)
# --------------------------------------------------------------------------
class Relojes:
    """offset = t_mono*1000 - time_boot_ms. Se toma el minimo de una ventana (la muestra
    con menos retraso de transporte) y se reinicia si el Pixhawk se reinicia."""

    def __init__(self):
        self.ventana = []
        self.off = None
        self.ult_tb = None

    def muestra(self, t_mono, tb_ms):
        if self.ult_tb is not None and tb_ms + 5000 < self.ult_tb:   # el Pixhawk se reinicio
            self.ventana.clear()
        self.ult_tb = tb_ms
        self.ventana.append(t_mono * 1000.0 - tb_ms)
        if len(self.ventana) > 500:
            del self.ventana[:250]
        self.off = min(self.ventana)

    def a_boot(self, t_mono):
        return None if self.off is None else t_mono * 1000.0 - self.off


# --------------------------------------------------------------------------
# Conexion
# --------------------------------------------------------------------------
def mavproxy_corre():
    """True si MAVProxy corre o su servicio esta activo o por reiniciarse (Restart=always:
    entre un fallo y el reinicio el servicio queda 'activating'). Asi el grabador no abre
    el USB mientras MAVProxy lo va a abrir."""
    try:
        r = subprocess.run(["pgrep", "-f", "mavproxy.py"], capture_output=True, timeout=2)
        if r.returncode == 0:
            return True
    except Exception:
        pass
    try:
        r = subprocess.run(["systemctl", "--user", "is-active", "mavproxy"],
                           capture_output=True, text=True, timeout=2)
        return r.stdout.strip() in ("active", "activating", "reloading")
    except Exception:
        return False


def puerto_usb(preferido):
    if preferido and preferido != "auto":
        return preferido if os.path.exists(preferido) else None
    ids = [p for p in sorted(glob.glob("/dev/serial/by-id/*"))
           if re.search(r"ardupilot|pixhawk|px4|cubepilot|holybro|mro", p, re.I)
           and "BL" not in os.path.basename(p)]          # no el bootloader (PX4_BL_FMU)
    if ids:
        return ids[0]
    acm = sorted(glob.glob("/dev/ttyACM*"))
    return acm[0] if acm else None


# --------------------------------------------------------------------------
# Camara (proceso aparte, para no competir con MAVLink por el GIL)
# --------------------------------------------------------------------------
def proceso_camara(ruta_csv, paquete):
    """Graba la deteccion del pad por cuadro. Corre en su propio proceso."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    sys.path.insert(0, os.path.join(paquete, "real"))
    sys.path.insert(0, os.path.join(paquete, "scripts"))
    from entradas_pi import EntradasPi, cargar_calibracion, cargar_config
    from vision_pad import DetectorPad
    cfg = cargar_config(os.path.join(paquete, "real", "config_dron.json"))
    K, dist = cargar_calibracion(cfg["camara"], base=os.path.join(paquete, "real"))
    pad = cfg["pad"]
    det = DetectorPad(pad["lado_grande_m"], pad["lado_chico_m"], K_=K, dist=dist,
                      centro_chico=pad.get("centro_chico_m"), preferir=pad.get("preferir", "grande"))
    ent = EntradasPi(cfg["camara"])
    vivo = [True]
    signal.signal(signal.SIGTERM, lambda *_: vivo.__setitem__(0, False))
    with open(ruta_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cuadro", "t_sensor_mono", "t_mono", "id", "x_cam", "y_cam", "z_cam", "lado_px",
                    "n_marcadores"])
        visto, t_disco = 0, time.monotonic()
        while vivo[0]:
            n, t_img, gris = ent.ultima_imagen()
            if n == visto or gris is None:
                time.sleep(0.002)
                continue
            visto = n
            try:
                dets = det.detectar(gris)
            except Exception:
                dets = []
            ahora = time.monotonic()
            if dets:
                d = dets[0]
                p = d["punto_cv"]
                w.writerow([n, f"{t_img:.6f}", f"{ahora:.6f}", d["id"], f"{p[0]:.4f}", f"{p[1]:.4f}",
                            f"{p[2]:.4f}", f"{d['lado_px']:.1f}", len(dets)])
            else:
                w.writerow([n, f"{t_img:.6f}", f"{ahora:.6f}", "", "", "", "", "", 0])
            if ahora - t_disco >= PERIODO_DISCO:
                t_disco = ahora
                f.flush()
                os.fsync(f.fileno())
        f.flush()
        os.fsync(f.fileno())
    ent.cerrar()


def throttled():
    try:
        r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2)
        return int(r.stdout.strip().split("=")[1], 16)
    except Exception:
        return None


# --------------------------------------------------------------------------
# Grabador
# --------------------------------------------------------------------------
class Grabador:
    def __init__(self, a):
        self.a = a
        self.dir = nueva_sesion(a.datos)
        self.eventos = Eventos(os.path.join(self.dir, "eventos.csv"))
        self.tablas = {}
        self.n = 0
        self.enlace = 0
        self.m = None
        self.via = None
        self.sys = self.comp = None
        self.relojes = Relojes()
        self.grabando = True
        self.vivo = True
        self.t_ult_msg = None
        self.t_pedir = 0.0
        self.sin_mavproxy = None
        self.conectado = False
        self.armado = None
        self.modo = None
        self.t_desarme = None
        self.param_pend = {}        # nombre -> intentos
        self.param_lectura = None   # lectura en curso: {"motivo", "t_mono", "valores"}
        self.t_param_envio = 0.0
        self.lecturas = []
        self.cuentas = {}           # tipo -> filas en la ventana de tasas
        self.ult_rapido = {}        # id de 50 Hz -> t_mono de la ultima llegada
        self.t_repide = {}          # id de 50 Hz -> t_mono de la ultima re-peticion
        self.t_huecos = 0.0
        self.repeticiones = 0
        self.t_ini = time.monotonic()
        self.cpu_ini = time.process_time()
        self.cam = None
        self.thr_ini = throttled()
        json_atomico(os.path.join(self.dir, "sesion.json"), {
            "sesion": os.path.basename(self.dir),
            "t_mono_inicio": self.t_ini,
            "uptime_s": float(leer("/proc/uptime", "0 0").split()[0]),
            "boot_id": leer("/proc/sys/kernel/random/boot_id"),
            "hora_pi_no_fiable": time.strftime("%Y-%m-%d %H:%M:%S %Z"),
            "argumentos": vars(a),
            "get_throttled_inicio": None if self.thr_ini is None else hex(self.thr_ini),
            "nota": "La Pi no tiene NTP: la hora de la Pi no es la real. Usar t_mono y tb_ms.",
        })
        self.evento("inicio", f"{os.path.basename(self.dir)} pid {os.getpid()} "
                              f"throttled {self.thr_ini if self.thr_ini is None else hex(self.thr_ini)}")

    # ---- utilidades ----
    def evento(self, tipo, detalle=""):
        t = time.monotonic()
        self.n += 1
        if self.grabando or tipo in ("disco_lleno", "fin"):
            self.eventos.anotar(self.n, t, self.relojes.a_boot(t), tipo, detalle)

    def enviar(self, fn):
        """Unico punto de salida hacia el Pixhawk."""
        try:
            fn()
        except Exception as e:
            self.evento("error_envio", repr(e))

    def pedir_tasas(self):
        for msg_id, hz in TASAS.items():
            self.enviar(lambda i=msg_id, h=hz: self.m.mav.command_long_send(
                self.sys, self.comp, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                i, int(1e6 / h), 0, 0, 0, 0, 0))

    def revisar_huecos(self, ahora):
        """Un REQUEST_DATA_STREAM de MAVProxy o de la estacion de tierra regresa los mensajes
        a 4 Hz. Ademas de la peticion cada 2 s, se vuelve a pedir en cuanto uno falta."""
        for i, hz in TASAS.items():
            if hz < 50:
                continue
            ult = self.ult_rapido.get(i)
            if ult is not None and ahora - ult > HUECO and ahora - self.t_repide.get(i, 0.0) > 1.0:
                self.t_repide[i] = ahora
                self.repeticiones += 1
                self.enviar(lambda i=i, h=hz: self.m.mav.command_long_send(
                    self.sys, self.comp, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    i, int(1e6 / h), 0, 0, 0, 0, 0))

    def leer_params(self, nombres, motivo):
        self.param_lectura = {"motivo": motivo, "t_mono": time.monotonic(),
                              "tb_ms_est": self.relojes.a_boot(time.monotonic()), "valores": {}}
        self.param_pend = {p: 0 for p in nombres}
        self.t_param_envio = 0.0

    def _params_tick(self, ahora):
        if not self.param_pend or ahora - self.t_param_envio < 1.0:
            return
        self.t_param_envio = ahora
        for p, k in list(self.param_pend.items()):
            if k >= 4:
                self.param_lectura["valores"][p] = None
                del self.param_pend[p]
                continue
            self.param_pend[p] = k + 1
            self.enviar(lambda nom=p: self.m.mav.param_request_read_send(
                self.sys, self.comp, nom.encode(), -1))
        if not self.param_pend:
            self._cerrar_lectura()

    def _cerrar_lectura(self):
        lec, self.param_lectura = self.param_lectura, None
        self.lecturas.append(lec)
        if self.grabando:
            json_atomico(os.path.join(self.dir, "parametros.json"), self.lecturas)
        faltan = [p for p, v in lec["valores"].items() if v is None]
        txt = ", ".join(f"{p}={v:g}" for p, v in lec["valores"].items()
                        if v is not None and p in ("MOT_THST_HOVER", "LOG_BITMASK"))
        self.evento("parametros", f"{lec['motivo']}: {len(lec['valores']) - len(faltan)} leidos"
                                  f"{', faltan ' + ' '.join(faltan) if faltan else ''}; {txt}")

    # ---- conexion ----
    def conectar(self):
        """Bloquea hasta tener HEARTBEAT del autopiloto. Prueba MAVProxy y, si no corre, USB."""
        intento = 0
        while self.vivo:
            intento += 1
            if mavproxy_corre():
                self.sin_mavproxy = None
            elif self.sin_mavproxy is None:
                self.sin_mavproxy = time.monotonic()
            # el USB solo si MAVProxy lleva SIN_MAVPROXY s sin correr (no en un reinicio suyo)
            usb = not self.a.solo_udp and self.sin_mavproxy is not None and \
                time.monotonic() - self.sin_mavproxy >= SIN_MAVPROXY
            if not usb:
                url, via = self.a.url, "udp"
            else:
                url, via = puerto_usb(self.a.serial), "usb"
                if url is None:
                    if intento == 1 or intento % 10 == 0:
                        self.evento("esperando", "MAVProxy no corre y no hay Pixhawk por USB")
                    self._dormir(1.0)
                    continue
            try:
                m = mavutil.mavlink_connection(url, baud=self.a.baud, source_system=self.a.sysid,
                                               source_component=mav.MAV_COMP_ID_ONBOARD_COMPUTER4)
            except Exception as e:
                if intento == 1 or intento % 10 == 0:
                    self.evento("error_conexion", f"{url}: {e!r}")
                self._dormir(1.0)
                continue
            hb = self._esperar_hb(m, 5.0)
            if hb is None:
                m.close()
                if intento == 1 or intento % 6 == 0:
                    self.evento("esperando", f"sin HEARTBEAT del autopiloto en {url}")
                continue
            self.m, self.via = m, via
            self.sys, self.comp = hb.get_srcSystem(), hb.get_srcComponent()
            self.enlace += 1
            self.conectado = True
            self.t_ult_msg = time.monotonic()
            self.evento("conectado" if self.enlace == 1 else "enlace_recuperado",
                        f"{url} ({via}), sistema {self.sys} comp {self.comp}, enlace {self.enlace}")
            self.pedir_tasas()
            self.t_pedir = time.monotonic()
            self.leer_params(PARAMS, "conexion" if self.enlace == 1 else "reconexion")
            self._registrar(hb, time.monotonic())
            return True
        return False

    def _esperar_hb(self, m, timeout):
        t0 = time.monotonic()
        while self.vivo and time.monotonic() - t0 < timeout:
            try:
                msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.2)
                continue
            if msg is not None and msg.type not in (mav.MAV_TYPE_GCS, mav.MAV_TYPE_ONBOARD_CONTROLLER) \
                    and msg.autopilot != mav.MAV_AUTOPILOT_INVALID:
                return msg
        return None

    def desconectar(self, motivo):
        if self.conectado:
            self.evento("enlace_perdido", motivo)
        self.conectado = False
        self.ult_rapido.clear()
        if self.param_lectura is not None:
            self.param_pend = {}
            self._cerrar_lectura()
        try:
            self.m.close()
        except Exception:
            pass
        self.m = None

    def _dormir(self, s):
        t0 = time.monotonic()
        while self.vivo and time.monotonic() - t0 < s:
            time.sleep(0.1)

    # ---- mensajes ----
    def _registrar(self, msg, ahora):
        tipo = msg.get_type()
        if tipo in NO_GRABAR:
            return
        tb, fuente = getattr(msg, "time_boot_ms", None), "msg"
        if tb is not None:
            self.relojes.muestra(ahora, tb)
        else:
            tu = getattr(msg, "time_usec", None)
            if tu and tu < 2 ** 32 and tipo != "SERVO_OUTPUT_RAW":
                tb, fuente = tu / 1000.0, "usec"
            else:   # SERVO_OUTPUT_RAW.time_usec es uint32 y da la vuelta cada 71 min
                tb, fuente = self.relojes.a_boot(ahora), "est"
            if tb is None:
                fuente = ""
        if tipo == "HEARTBEAT":
            self._heartbeat(msg)
        elif tipo == "STATUSTEXT":
            self.evento("statustext", f"[{msg.severity}] {msg.text}")
        elif tipo == "PARAM_VALUE" and self.param_lectura is not None:
            nom = msg.param_id
            if nom in self.param_pend:
                del self.param_pend[nom]
                self.param_lectura["valores"][nom] = float(msg.param_value)
                if not self.param_pend:
                    self._cerrar_lectura()
        self.cuentas[tipo] = self.cuentas.get(tipo, 0) + 1
        mid = msg.get_msgId()
        if mid in TASAS:
            self.ult_rapido[mid] = ahora
        if not self.grabando:
            return
        t = self.tablas.get(tipo)
        if t is None:
            t = self.tablas[tipo] = Tabla(os.path.join(self.dir, f"{tipo}.csv"), type(msg))
        self.n += 1
        t.escribir([self.n, f"{ahora:.6f}", "" if tb is None else (f"{tb:.1f}" if fuente == "est" else int(tb)),
                    fuente, self.enlace, msg.get_seq()], msg)

    def _heartbeat(self, msg):
        armado = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        modo = MODOS.get(msg.custom_mode, str(msg.custom_mode))
        if self.armado is None:
            self.evento("estado_inicial", f"{'ARMADO' if armado else 'desarmado'}, modo {modo}")
        else:
            if armado != self.armado:
                self.evento("armado" if armado else "desarmado", f"modo {modo}")
                if not armado:
                    self.t_desarme = time.monotonic()
            if modo != self.modo:
                self.evento("modo", f"{self.modo} -> {modo}")
        self.armado, self.modo = armado, modo

    # ---- periodico ----
    def guardar(self):
        for t in list(self.tablas.values()):
            try:
                t.guardar()
            except Exception as e:
                self.evento("error_disco", repr(e))
        self.eventos.guardar()

    def revisar_disco(self):
        libre = shutil.disk_usage(self.dir).free
        if self.grabando and libre < self.a.min_libre_gb * 1e9:
            self.evento("disco_lleno", f"libres {libre / 1e9:.2f} GB < {self.a.min_libre_gb} GB: "
                                       "se deja de grabar")
            self.guardar()
            for t in self.tablas.values():
                t.cerrar()
            self.tablas.clear()
            self.grabando = False
            self.parar_camara("disco lleno")

    def resumen_tasas(self, dt):
        txt = " ".join(f"{k}={v / dt:.1f}" for k, v in sorted(self.cuentas.items()))
        cpu = 100.0 * (time.process_time() - self.cpu_tasas[0]) / max(time.monotonic() - self.cpu_tasas[1], 1e-6)
        self.cpu_tasas = (time.process_time(), time.monotonic())
        self.evento("tasas", f"cpu {cpu:.1f}% re-peticiones {self.repeticiones} | {txt}")
        bajas = [nombre_msg(i) for i, hz in TASAS.items() if hz >= 50
                 and self.cuentas.get(nombre_msg(i), 0) / dt < 45]
        self.cuentas = {}
        return bajas

    # ---- camara ----
    def iniciar_camara(self):
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        self.cam = ctx.Process(target=proceso_camara, daemon=True,
                               args=(os.path.join(self.dir, "camara.csv"), self.a.paquete))
        self.cam.start()
        self.evento("camara", f"iniciada (pid {self.cam.pid})")

    def parar_camara(self, motivo):
        if self.cam is None:
            return
        self.cam.terminate()
        self.cam.join(3)
        if self.cam.is_alive():
            self.cam.kill()
        self.cam = None
        self.evento("camara", f"detenida: {motivo}")

    # ---- lazo principal ----
    def correr(self):
        self.cpu_tasas = (time.process_time(), time.monotonic())
        t_disco = t_tasas = time.monotonic()
        t_revisa_usb = 0.0
        if self.a.camara:
            self.iniciar_camara()
        while self.vivo:
            if not self.conectado:
                if not self.conectar():
                    break
            ahora = time.monotonic()
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.1)
            except Exception as e:
                self.desconectar(f"error de lectura: {e!r}")
                continue
            ahora = time.monotonic()
            if msg is not None and msg.get_srcSystem() == self.sys:
                self.t_ult_msg = ahora
                try:
                    self._registrar(msg, ahora)
                except Exception as e:
                    self.evento("error_mensaje", f"{msg.get_type()}: {e!r}")
            # periodicos
            if ahora - self.t_ult_msg > SIN_ENLACE:
                self.desconectar(f"{SIN_ENLACE:.0f} s sin mensajes ({self.via})")
                continue
            if ahora - self.t_pedir >= PERIODO_PEDIR:
                self.t_pedir = ahora
                self.pedir_tasas()
            if ahora - self.t_huecos >= 0.05:
                self.t_huecos = ahora
                self.revisar_huecos(ahora)
            self._params_tick(ahora)
            if self.t_desarme is not None and ahora - self.t_desarme >= ESPERA_HOVER:
                self.t_desarme = None
                if self.param_lectura is None:
                    self.leer_params(["MOT_THST_HOVER"], "desarme+5s")
            if ahora - t_disco >= PERIODO_DISCO:
                t_disco = ahora
                if self.grabando:
                    self.guardar()
            if ahora - t_tasas >= PERIODO_TASAS:
                bajas = self.resumen_tasas(ahora - t_tasas)
                t_tasas = ahora
                self.revisar_disco()
                if self.cam is not None:
                    thr = throttled()
                    if bajas:
                        self.parar_camara(f"tasas < 45 Hz: {' '.join(bajas)}")
                    elif thr is not None and thr & 0xF:
                        self.parar_camara(f"get_throttled {hex(thr)}")
                    elif not self.cam.is_alive():
                        self.cam = None
                        self.evento("camara", "el proceso de la camara termino solo")
            if self.via == "usb" and ahora - t_revisa_usb > 1.0:
                t_revisa_usb = ahora
                if mavproxy_corre():           # MAVProxy necesita el USB: pasar a UDP
                    self.desconectar("MAVProxy arranco: se suelta el USB")
        self.cerrar()

    def parar(self, *_):
        self.vivo = False

    def cerrar(self):
        self.parar_camara("fin")
        self.evento("fin", f"filas {self.n}")
        if self.grabando:
            for t in self.tablas.values():
                try:
                    t.cerrar()
                except Exception:
                    pass
        self.eventos.cerrar()
        try:
            self.m.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="udpin:127.0.0.1:14553",
                    help="salida de MAVProxy (por defecto udpin:127.0.0.1:14553)")
    ap.add_argument("--serial", default="auto",
                    help="puerto USB si MAVProxy no corre (auto: /dev/serial/by-id del Pixhawk o /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--solo-udp", action="store_true", help="no abrir nunca el USB")
    ap.add_argument("--sysid", type=int, default=254, help="system id propio (el de MAVProxy es 255)")
    ap.add_argument("--datos", default=os.path.join(AQUI, "datos"))
    ap.add_argument("--min-libre-gb", type=float, default=1.0)
    ap.add_argument("--prueba", type=float, default=0, metavar="S",
                    help="grabar S segundos e imprimir tasas, filas y CPU")
    ap.add_argument("--camara", action="store_true", help="grabar tambien la deteccion del pad")
    ap.add_argument("--paquete", default=os.path.expanduser("~/dron_f450_sim"),
                    help="carpeta de dron_f450_sim (para --camara)")
    a = ap.parse_args()

    g = Grabador(a)
    signal.signal(signal.SIGTERM, g.parar)
    signal.signal(signal.SIGINT, g.parar)
    if a.prueba > 0:
        signal.signal(signal.SIGALRM, g.parar)
        signal.setitimer(signal.ITIMER_REAL, a.prueba)
    print(f"Grabando en {g.dir}", flush=True)
    g.correr()

    dur = time.monotonic() - g.t_ini
    cpu = 100.0 * (time.process_time() - g.cpu_ini) / dur
    if a.prueba > 0:
        print(f"\n===== PRUEBA: {dur:.1f} s, sesion {os.path.basename(g.dir)} =====")
        print(f"{'mensaje':24s} {'pedido':>7s} {'logrado':>8s} {'filas':>7s}")
        pedidos = {nombre_msg(i): hz for i, hz in TASAS.items()}
        nombres = sorted(set(g.tablas) | set(pedidos), key=lambda k: (-pedidos.get(k, 0), k))
        for k in nombres:
            filas = g.tablas[k].filas if k in g.tablas else 0
            ok = ""
            if pedidos.get(k, 0) >= 50:
                ok = "OK" if filas / dur >= 45 else "BAJO"
            print(f"{k:24s} {pedidos.get(k, ''):>7} {filas / dur:8.1f} {filas:7d} {ok}")
        print(f"CPU del grabador: {cpu:.1f} % de un nucleo (time.process_time / tiempo real)")
    else:
        print(f"Fin: {dur:.0f} s, CPU {cpu:.1f} %, sesion {g.dir}")


if __name__ == "__main__":
    main()
