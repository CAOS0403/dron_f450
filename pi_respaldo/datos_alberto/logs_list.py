#!/usr/bin/env python3
"""Solo lectura: lista los logs .bin de la SD de la Pixhawk (LOG_REQUEST_LIST) y, con
--get N [N ...], los descarga a ./bin/N.bin (LOG_REQUEST_DATA). No borra nada."""
import argparse
import os
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument("--get", type=int, nargs="*", default=[])
args = ap.parse_args()
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551", source_system=255, source_component=190)
if m.wait_heartbeat(timeout=10) is None:
    raise SystemExit("sin heartbeat")
S, C = m.target_system, m.target_component

m.mav.log_request_list_send(S, C, 0, 0xFFFF)
entries, t_last = {}, time.time()
while time.time() - t_last < 3:
    msg = m.recv_match(type="LOG_ENTRY", blocking=True, timeout=1)
    if msg and msg.num_logs:
        entries[msg.id] = msg
        t_last = time.time()
for i in sorted(entries):
    e = entries[i]
    when = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(e.time_utc)) + " UTC" if e.time_utc else "sin hora UTC"
    print(f"log {i:3d}  {e.size / 1024:9.1f} KiB  {when}")
print(f"{len(entries)} logs")

os.makedirs("bin", exist_ok=True)
for n in args.get:
    size = entries[n].size
    buf = bytearray(size)
    got = set()
    t0 = time.time()
    while len(got) * 90 < size and time.time() - t0 < 600:
        missing = [o for o in range(0, size, 90) if o not in got]
        start = missing[0]
        end = start
        while end + 90 in missing or end == start:  # pedir el tramo contiguo que falta
            end += 90
            if end >= size:
                break
        m.mav.log_request_data_send(S, C, n, start, end - start)
        t_rx = time.time()
        while time.time() - t_rx < 1:
            msg = m.recv_match(type="LOG_DATA", blocking=True, timeout=0.5)
            if msg is None or msg.id != n:
                continue
            buf[msg.ofs:msg.ofs + msg.count] = bytes(msg.data[:msg.count])
            got.add(msg.ofs)
            t_rx = time.time()
            if msg.ofs + 90 >= end:
                break
    m.mav.log_request_end_send(S, C)
    with open(f"bin/{n}.bin", "wb") as f:
        f.write(buf)
    print(f"log {n}: {len(got) * 90 >= size and 'completo' or 'INCOMPLETO'} {size} B en {time.time() - t0:.0f} s")
