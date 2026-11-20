"""Prueba de solo lectura: heartbeat, modo, actitud, batería. No arma ni manda comandos."""
import sys, time
from pymavlink import mavutil

url = sys.argv[1] if len(sys.argv) > 1 else "udpin:127.0.0.1:14551"
m = mavutil.mavlink_connection(url, source_system=255)
print("Esperando heartbeat en", url)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("Sin heartbeat: ¿Pixhawk conectada y servicio mavproxy activo?")
ap = mavutil.mavlink.enums["MAV_AUTOPILOT"][hb.autopilot].name
print(f"Conectado: sys {m.target_system} comp {m.target_component}, autopilot {ap}")
m.mav.request_data_stream_send(m.target_system, m.target_component,
                               mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
t0 = time.time()
while time.time() - t0 < 5:
    msg = m.recv_match(type=["HEARTBEAT", "ATTITUDE", "SYS_STATUS"], blocking=True, timeout=1)
    if msg is None:
        continue
    t = msg.get_type()
    if t == "HEARTBEAT" and msg.get_srcSystem() == m.target_system:
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f"modo={m.flightmode} armado={armed}")
    elif t == "ATTITUDE":
        print(f"roll={msg.roll*57.3:6.1f} pitch={msg.pitch*57.3:6.1f} yaw={msg.yaw*57.3:6.1f}")
    elif t == "SYS_STATUS":
        print(f"bateria={msg.voltage_battery/1000:.2f} V")
