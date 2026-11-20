"""Muestra versión de firmware y parámetros relevantes para GUIDED_NOGPS (solo lectura)."""
import time
from pymavlink import mavutil
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551", source_system=255)
m.wait_heartbeat(timeout=10)
m.mav.command_long_send(m.target_system, m.target_component,
    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
names = ["FRAME_CLASS", "FRAME_TYPE", "GUID_OPTIONS", "ARMING_CHECK", "FS_GCS_ENABLE", "SYSID_MYGCS"]
for n in names:
    m.mav.param_request_read_send(m.target_system, m.target_component, n.encode(), -1)
t0, seen = time.time(), set()
while time.time() - t0 < 6 and len(seen) < len(names) + 1:
    msg = m.recv_match(type=["AUTOPILOT_VERSION", "PARAM_VALUE", "STATUSTEXT"], blocking=True, timeout=1)
    if msg is None: continue
    t = msg.get_type()
    if t == "AUTOPILOT_VERSION" and "ver" not in seen:
        v = msg.flight_sw_version
        print(f"firmware {v>>24 & 0xff}.{v>>16 & 0xff}.{v>>8 & 0xff}"); seen.add("ver")
    elif t == "PARAM_VALUE" and msg.param_id in names and msg.param_id not in seen:
        print(f"{msg.param_id} = {msg.param_value:g}"); seen.add(msg.param_id)
    elif t == "STATUSTEXT":
        print("msg:", msg.text)
