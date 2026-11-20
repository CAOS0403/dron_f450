"""Interfaz MAVLink con la Pixhawk (ArduCopter) para control de actitud en GUIDED_NOGPS.

Conecta por el servicio mavproxy (udpin:127.0.0.1:14551).

    from fc import FlightController
    fc = FlightController()
    fc.set_mode("GUIDED_NOGPS")
    fc.arm()
    fc.send_attitude(roll_deg=2, pitch_deg=-3, thrust=0.5)   # mandar a >= 10 Hz

Con GUID_OPTIONS=0 (valor actual), ArduPilot interpreta `thrust` como tasa de subida:
    0.5 = mantener altura, >0.5 sube, <0.5 baja  (escala con PILOT_SPEED_UP/DN).
Si GUID_OPTIONS tiene el bit 3 (valor 8), `thrust` pasa a ser empuje directo 0..1.
"""
import math
import threading
import time

from pymavlink import mavutil

MAV = mavutil.mavlink
# Ignorar las tasas del cuerpo: solo se usa el cuaternion (roll, pitch, yaw absolutos)
TYPEMASK_ATTITUDE_ONLY = (MAV.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
                          | MAV.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
                          | MAV.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE)


def euler_to_quat(roll, pitch, yaw):
    """Radianes -> cuaternion [w, x, y, z] (convencion ZYX, la de MAVLink)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


class FlightController:
    def __init__(self, url="udpin:127.0.0.1:14551", timeout=10):
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=191)
        hb = self.m.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise RuntimeError(f"Sin heartbeat en {url}: revisa la Pixhawk y `systemctl --user status mavproxy`")
        self.sys, self.comp = self.m.target_system, self.m.target_component
        self.attitude = None      # ultimo mensaje ATTITUDE (rad)
        self.servo = None         # ultimo SERVO_OUTPUT_RAW
        self.battery_v = None     # V, de SYS_STATUS
        self.nav = None           # ultimo NAV_CONTROLLER_OUTPUT (nav_roll/nav_pitch = objetivo, deg)
        self.vfr = None           # ultimo VFR_HUD (climb = velocidad vertical del EKF, m/s)
        self.armed = False
        self.mode = None
        self.yaw_hold = None      # rumbo fijado en el primer send_attitude (rad)
        self.params = {}          # PARAM_VALUE recibidos {nombre: valor}
        self._acks = {}
        self._lock = threading.Lock()
        self._running = True
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._heartbeat_loop, daemon=True).start()
        self.set_rate(MAV.MAVLINK_MSG_ID_ATTITUDE, 50)

    # ---- hilos de fondo ----
    def _rx_loop(self):
        while self._running:
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != self.sys:
                continue
            t = msg.get_type()
            if t == "ATTITUDE":
                self.attitude = msg
            elif t == "SERVO_OUTPUT_RAW":
                self.servo = msg
            elif t == "SYS_STATUS":
                self.battery_v = msg.voltage_battery / 1000 if msg.voltage_battery != 65535 else None
            elif t == "NAV_CONTROLLER_OUTPUT":
                self.nav = msg
            elif t == "VFR_HUD":
                self.vfr = msg
            elif t == "HEARTBEAT" and msg.get_srcComponent() == MAV.MAV_COMP_ID_AUTOPILOT1:
                self.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = mavutil.mode_string_v10(msg)
            elif t == "PARAM_VALUE":
                with self._lock:
                    self.params[msg.param_id] = msg.param_value
            elif t == "COMMAND_ACK":
                with self._lock:
                    self._acks[msg.command] = msg.result
            elif t == "STATUSTEXT":
                print(f"[FC] {msg.text}", flush=True)

    def _heartbeat_loop(self):
        while self._running:
            self.m.mav.heartbeat_send(MAV.MAV_TYPE_ONBOARD_CONTROLLER, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)

    # ---- comandos ----
    def command(self, cmd, *params, timeout=3.0):
        """COMMAND_LONG y espera el COMMAND_ACK. Devuelve True si fue aceptado."""
        p = list(params) + [0] * (7 - len(params))
        with self._lock:
            self._acks.pop(cmd, None)
        self.m.mav.command_long_send(self.sys, self.comp, cmd, 0, *p)
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self._lock:
                if cmd in self._acks:
                    return self._acks.pop(cmd) == MAV.MAV_RESULT_ACCEPTED
            time.sleep(0.02)
        return False

    def set_rate(self, msg_id, hz):
        return self.command(MAV.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)

    def get_param(self, name, timeout=3.0):
        with self._lock:
            self.params.pop(name, None)
        self.m.mav.param_request_read_send(self.sys, self.comp, name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self._lock:
                if name in self.params:
                    return self.params[name]
            time.sleep(0.02)
        return None

    def set_param(self, name, value, timeout=3.0):
        """Escribe un parametro y confirma que la Pixhawk lo devuelve con ese valor."""
        with self._lock:
            self.params.pop(name, None)
        self.m.mav.param_set_send(self.sys, self.comp, name.encode(), float(value),
                                  MAV.MAV_PARAM_TYPE_REAL32)
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self._lock:
                if name in self.params:
                    return abs(self.params[name] - value) < 1e-3
            time.sleep(0.02)
        return False

    def set_mode(self, name, timeout=3.0):
        mode_id = self.m.mode_mapping()[name]
        self.command(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.mode == name:
                return True
            time.sleep(0.05)
        return False

    def arm(self, force=False, timeout=5.0):
        """force=True salta los prearm checks (solo banco, nunca para volar)."""
        self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196 if force else 0)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.armed:
                return True
            time.sleep(0.05)
        return False

    def disarm(self, force=False):
        self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)

    def send_attitude(self, roll_deg=0.0, pitch_deg=0.0, yaw_deg=None, thrust=0.5):
        """Actitud objetivo. yaw_deg=None mantiene el rumbo que tenia al primer envio.

        Mandar a >= 10 Hz: si deja de llegar (GUID_TIMEOUT, 3 s por defecto)
        ArduPilot nivela el dron y mantiene altura.
        """
        if yaw_deg is None:
            if self.yaw_hold is None:
                self.yaw_hold = self.attitude.yaw if self.attitude else 0.0
            yaw = self.yaw_hold
        else:
            yaw = math.radians(yaw_deg)
        q = euler_to_quat(math.radians(roll_deg), math.radians(pitch_deg), yaw)
        self.m.mav.set_attitude_target_send(
            0, self.sys, self.comp, TYPEMASK_ATTITUDE_ONLY, q, 0, 0, 0, thrust)

    def close(self):
        self._running = False
        self.m.close()
