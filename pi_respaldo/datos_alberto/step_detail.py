#!/usr/bin/env python3
"""Detalle de un .bin: tasas de log por mensaje, ATT/RATE/RCOU en una ventana.
    python3 step_detail.py bin/168.bin t_ini t_fin"""
import collections
import sys

from pymavlink import mavutil

path, ta, tb = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
m = mavutil.mavlink_connection(path)
count, first, last = collections.Counter(), {}, {}
rows = []
while True:
    msg = m.recv_match(type=["ATT", "RATE", "RCOU", "CTUN", "BAT", "PARM", "MODE", "ARM", "EV"])
    if msg is None:
        break
    ty = msg.get_type()
    t = getattr(msg, "TimeUS", 0) / 1e6
    if ty == "PARM":
        if msg.Name in ("LOG_DISARMED", "LOG_BITMASK", "ATC_INPUT_TC", "GUID_OPTIONS", "ATC_RAT_RLL_I"):
            rows.append((t, f"PARM {msg.Name}={msg.Value:g}"))
        continue
    count[ty] += 1
    first.setdefault(ty, t)
    last[ty] = t
    if ty in ("MODE", "ARM", "EV"):
        rows.append((t, f"{ty} {msg.to_dict()}"))
    elif ta <= t <= tb:
        if ty == "ATT":
            rows.append((t, f"ATT  DesR {msg.DesRoll:+6.2f} R {msg.Roll:+6.2f}  DesP {msg.DesPitch:+6.2f} P {msg.Pitch:+6.2f}"))
        elif ty == "RATE":
            rows.append((t, f"RATE RDes {msg.RDes:+7.2f} R {msg.R:+7.2f} ROut {msg.ROut:+.3f} | PDes {msg.PDes:+7.2f} P {msg.P:+7.2f} POut {msg.POut:+.3f} | AOut {msg.AOut:.3f}"))
        elif ty == "RCOU":
            rows.append((t, f"RCOU {msg.C1} {msg.C2} {msg.C3} {msg.C4}"))
        elif ty == "CTUN":
            rows.append((t, f"CTUN ThI {msg.ThI:.3f} ThO {msg.ThO:.3f} Alt {msg.Alt:.2f} BAlt {msg.BAlt:.2f}"))
for ty in sorted(count):
    d = last[ty] - first[ty]
    print(f"{ty:5s} n={count[ty]:6d}  {first[ty]:8.2f}-{last[ty]:8.2f}  {count[ty] / d if d else 0:6.1f} Hz")
for t, s in sorted(rows):
    print(f"{t:9.3f} {s}")
