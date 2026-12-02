#!/usr/bin/env python3
"""Diagnostico completo de la Pixhawk por MAVLink (solo lectura)."""
import time, math, json, os, statistics as st
from pymavlink import mavutil
m = mavutil.mavlink_connection("udpin:127.0.0.1:14551")
hb = m.wait_heartbeat(timeout=15)
if not hb:
    print("SIN HEARTBEAT: la Pixhawk no habla por la UART (revisa TELEM2 <-> GPIO14/15 y GND)"); raise SystemExit
print("HEARTBEAT ok  modo", m.flightmode, "armado", bool(hb.base_mode & 128))
m.mav.request_data_stream_send(m.target_system, m.target_component, 0, 10, 1)
for mid in (30, 27, 241, 36, 65, 1, 147, 116, 129):   # ATTITUDE RAW_IMU VIBRATION SERVO RC SYS_STATUS BATTERY SCALED_IMU2 SCALED_IMU3
    m.mav.command_long_send(m.target_system, m.target_component, 511, 0, mid, 100000, 0, 0, 0, 0, 0)
want = {}
texts = []
att, vib, imu1, imu2, imu3 = [], [], [], [], []
t = time.time()
while time.time() - t < 8:
    x = m.recv_match(blocking=True, timeout=1)
    if not x or x.get_srcSystem() != m.target_system: continue
    k = x.get_type()
    want[k] = x
    if k == "STATUSTEXT": texts.append(x.text)
    elif k == "ATTITUDE": att.append((math.degrees(x.roll), math.degrees(x.pitch), math.degrees(x.yaw)))
    elif k == "VIBRATION": vib.append((x.vibration_x, x.vibration_y, x.vibration_z, x.clipping_0, x.clipping_1, x.clipping_2))
    elif k == "SCALED_IMU": imu1.append((x.xacc, x.yacc, x.zacc, x.xmag, x.ymag, x.zmag))
    elif k == "SCALED_IMU2": imu2.append((x.xacc, x.yacc, x.zacc, x.xmag, x.ymag, x.zmag))
    elif k == "SCALED_IMU3": imu3.append((x.xacc, x.yacc, x.zacc, x.xmag, x.ymag, x.zmag))
s = want.get("SYS_STATUS")
if s:
    names = {0: "gyro", 1: "accel", 2: "mag", 3: "baro", 5: "gps", 10: "rate_ctrl", 11: "att_ctrl", 15: "motor_out", 16: "rc", 21: "ahrs", 24: "logging", 25: "battery", 28: "prearm"}
    bad = [names.get(b, b) for b in range(32) if s.onboard_control_sensors_enabled >> b & 1 and not s.onboard_control_sensors_health >> b & 1]
    pres = [names.get(b, b) for b in names if s.onboard_control_sensors_present >> b & 1]
    print("SENSORES presentes:", pres)
    print("NO SANOS:", bad or "ninguno")
    print("BATERIA %.2f V  %.1f A  %d%%" % (s.voltage_battery / 1000, s.current_battery / 100, s.battery_remaining))
if att:
    print("ACTITUD roll %.1f  pitch %.1f  yaw %.0f" % tuple(st.mean(a[i] for a in att) for i in range(3)))
for nom, d in (("IMU1", imu1), ("IMU2", imu2), ("IMU3", imu3)):
    if d:
        a = [st.mean(v[i] for v in d) for i in range(6)]
        print(f"{nom} acc mg ({a[0]:.0f},{a[1]:.0f},{a[2]:.0f}) |g|={math.sqrt(a[0]**2+a[1]**2+a[2]**2):.0f}  mag ({a[3]:.0f},{a[4]:.0f},{a[5]:.0f})")
if vib: print("VIBRACION reposo x %.2f y %.2f z %.2f  clipping %s" % (*[st.mean(v[i] for v in vib) for i in range(3)], vib[-1][3:]))
r = want.get("RC_CHANNELS")
if r: print("RC canales", r.chancount, [getattr(r, "chan%d_raw" % i) for i in range(1, 9)])
sv = want.get("SERVO_OUTPUT_RAW")
if sv: print("SALIDAS", [getattr(sv, "servo%d_raw" % i) for i in range(1, 9)])
ps = want.get("POWER_STATUS")
if ps: print("POWER Vcc %.2f V  Vservo %.2f V  flags %d" % (ps.Vcc / 1000, ps.Vservo / 1000, ps.flags))
sp = want.get("SCALED_PRESSURE")
if sp: print("BARO %.2f hPa  %.1f C" % (sp.press_abs, sp.temperature / 100))
print("STATUSTEXT:", sorted(set(texts)))

def get(p):
    for _ in range(4):
        m.mav.param_request_read_send(m.target_system, m.target_component, p.encode(), -1)
        r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        while r and r.param_id != p: r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if r: return round(r.param_value, 4)
P = ["FRAME_CLASS", "FRAME_TYPE", "AHRS_ORIENTATION", "SERVO1_FUNCTION", "SERVO2_FUNCTION", "SERVO3_FUNCTION", "SERVO4_FUNCTION",
     "MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_THST_HOVER", "MOT_SPIN_ARM", "MOT_SPIN_MIN", "BATT_MONITOR", "BATT_CAPACITY",
     "SERIAL2_BAUD", "SERIAL2_PROTOCOL", "FLTMODE_CH", "FLTMODE1", "FLTMODE4", "FLTMODE6", "RC6_OPTION", "FS_THR_ENABLE",
     "RC3_MIN", "RC3_MAX", "RC4_TRIM", "AHRS_TRIM_X", "AHRS_TRIM_Y", "INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z",
     "COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z", "COMPASS_USE", "COMPASS_ORIENT", "COMPASS_EXTERNAL",
     "INS_ENABLE_MASK", "INS_USE", "INS_USE2", "INS_USE3", "INS_ACCEL_FILTER", "INS_GYRO_FILTER", "GUID_OPTIONS", "ESC_CALIBRATION", "ARMING_CHECK"]
vals = {p: get(p) for p in P}
print("PARAMS", json.dumps(vals))
json.dump(vals, open(os.path.expanduser("~/calib_20261110/diag_params_%s.json" % time.strftime("%H%M%S")), "w"), indent=1)
