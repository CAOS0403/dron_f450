#!/usr/bin/env python3
"""Resumen de .bin: duracion, armados, modos y escalones de ATT.DesRoll/DesPitch (>=3 deg).
    python3 bin_summary.py bin/*.bin"""
import sys

from pymavlink import mavutil

MODES = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 5: "LOITER", 9: "LAND", 20: "GUIDED_NOGPS"}
for path in sys.argv[1:]:
    m = mavutil.mavlink_connection(path)
    t0 = t1 = None
    events, att, max_des = [], 0, [0.0, 0.0]
    prev_des = None
    while True:
        msg = m.recv_match(type=["ATT", "MODE", "ARM", "EV", "MSG"])
        if msg is None:
            break
        ty = msg.get_type()
        t = getattr(msg, "TimeUS", 0) / 1e6
        t0 = t if t0 is None else t0
        t1 = t
        if ty == "ATT":
            att += 1
            max_des = [max(max_des[0], abs(msg.DesRoll)), max(max_des[1], abs(msg.DesPitch))]
            des = (round(msg.DesRoll), round(msg.DesPitch))
            if prev_des is not None and des != prev_des and (max(map(abs, des)) >= 3 or max(map(abs, prev_des)) >= 3):
                if not events or events[-1][1] != f"des {des}":
                    events.append((t, f"des {des}"))
            prev_des = des
        elif ty == "MODE":
            events.append((t, f"MODE {MODES.get(msg.Mode, msg.Mode)}"))
        elif ty == "ARM":
            events.append((t, f"ARM state={msg.ArmState}"))
        elif ty == "MSG" and any(k in msg.Message for k in ("Arm", "Disarm", "PreArm", "V4.")):
            events.append((t, f"MSG {msg.Message}"))
    n_steps = sum(e[1].startswith("des") for e in events)
    print(f"== {path}: {t0 or 0:.1f}-{t1 or 0:.1f} s ({(t1 or 0) - (t0 or 0):.0f} s), ATT {att}, "
          f"max|DesRoll| {max_des[0]:.1f} max|DesPitch| {max_des[1]:.1f}, cambios de objetivo {n_steps}")
    shown = [e for e in events if not e[1].startswith("des")] + [e for e in events if e[1].startswith("des")][:40]
    for t, e in sorted(shown):
        print(f"   {t:8.2f}  {e}")
