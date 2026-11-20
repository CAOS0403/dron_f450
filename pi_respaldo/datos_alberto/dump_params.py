#!/usr/bin/env python3
"""Solo lectura: descarga TODOS los parametros y la version del firmware.
Guarda f450.param (formato MAVProxy 'NOMBRE valor') y version.txt."""
import sys
import time
from pymavlink import mavutil

out = sys.argv[1] if len(sys.argv) > 1 else "f450.param"
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551", source_system=255, source_component=190)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    raise SystemExit("sin heartbeat")
m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
m.mav.param_request_list_send(m.target_system, m.target_component)
params, total, ver, texts = {}, None, None, []
t_last = time.time()
while time.time() - t_last < 5:
    msg = m.recv_match(type=["PARAM_VALUE", "AUTOPILOT_VERSION", "STATUSTEXT"], blocking=True, timeout=1)
    if msg is None:
        if total and len(params) < total:  # pedir los que faltan, uno por uno
            for i in set(range(total)) - {p[1] for p in params.values()}:
                m.mav.param_request_read_send(m.target_system, m.target_component, b"", i)
        continue
    t = msg.get_type()
    if t == "PARAM_VALUE":
        params[msg.param_id] = (msg.param_value, msg.param_index)
        total = msg.param_count
        t_last = time.time()
    elif t == "AUTOPILOT_VERSION":
        ver = msg
    elif t == "STATUSTEXT":
        texts.append(msg.text)
    if total and len(params) >= total and ver:
        break

with open(out, "w") as f:
    for n in sorted(params):
        f.write(f"{n:<16} {params[n][0]:.6g}\n")
print(f"{len(params)} de {total} parametros -> {out}")
if ver:
    v = ver.flight_sw_version
    githash = bytes(ver.flight_custom_version).rstrip(b"\0").decode(errors="replace")
    print(f"firmware {v >> 24 & 0xff}.{v >> 16 & 0xff}.{v >> 8 & 0xff} tipo={v & 0xff} git={githash} "
          f"board_version=0x{ver.board_version:x} uid={ver.uid}")
for s in texts:
    print("FC:", s)
