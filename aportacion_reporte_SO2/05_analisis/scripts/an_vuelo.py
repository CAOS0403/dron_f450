import csv, sys, math, statistics as st
d = sys.argv[1]
def rows(n):
    try: return list(csv.DictReader(open(f"{d}/{n}.csv")))
    except Exception: return []
ev = list(csv.reader(open(f"{d}/eventos.csv")))
segs, a = [], None
for r in ev:
    if len(r) > 3 and r[3] == "armado" and r[2]: a = float(r[2])
    if len(r) > 3 and r[3] == "desarmado" and a is not None and r[2]: segs.append((a, float(r[2]))); a = None
sv = rows("SERVO_OUTPUT_RAW"); vb = rows("VIBRATION"); at = rows("ATTITUDE"); hud = rows("VFR_HUD"); rc = rows("RC_CHANNELS"); pr = rows("SCALED_PRESSURE"); sy = rows("SYS_STATUS")
def w(rs, t0, t1): return [r for r in rs if r.get("tb_ms") and t0 <= float(r["tb_ms"]) <= t1]
for t0, t1 in segs:
    if t1 - t0 < 8000: continue
    S = w(sv, t0, t1)
    fly = [r for r in S if st.mean(int(r["servo%d_raw" % i]) for i in range(1, 5)) > 1400]
    print(f"\n=== armado {(t1-t0)/1000:.0f} s   muestras con motores >1400: {len(fly)}")
    if len(fly) < 20: continue
    f0, f1 = float(fly[0]["tb_ms"]), float(fly[-1]["tb_ms"])
    V = w(vb, f0, f1)
    if V:
        for ax in "xyz":
            v = [float(r["vibration_" + ax]) for r in V]
            print(f"  vib {ax}: media {st.mean(v):5.1f}  p95 {sorted(v)[int(.95*len(v))]:5.1f}  max {max(v):5.1f}")
        c = [int(V[-1]["clipping_%d" % i]) - int(V[0]["clipping_%d" % i]) for i in range(3)]
        print("  clipping nuevo:", c)
    mm = [st.mean(int(r["servo%d_raw" % i]) for r in fly) for i in range(1, 5)]
    print("  PWM medio S1..S4:", [round(x) for x in mm], " diag S1+S2 vs S3+S4:", round((mm[0] + mm[1] - mm[2] - mm[3]) / 2))
    A = w(at, f0, f1)
    if A:
        rl = [math.degrees(float(r["roll"])) for r in A]; pt = [math.degrees(float(r["pitch"])) for r in A]
        yw = [math.degrees(float(r["yaw"])) for r in A]
        print(f"  roll med {st.median(rl):+.1f} (p5 {sorted(rl)[len(rl)//20]:+.1f} p95 {sorted(rl)[len(rl)*19//20]:+.1f})  pitch med {st.median(pt):+.1f} (p5 {sorted(pt)[len(pt)//20]:+.1f} p95 {sorted(pt)[len(pt)*19//20]:+.1f})")
        dyaw = (yw[-1] - yw[0] + 540) % 360 - 180
        print(f"  yaw {yw[0]:.0f} -> {yw[-1]:.0f}  (cambio neto {dyaw:+.0f} deg en {(f1-f0)/1000:.0f} s)")
    H = w(hud, f0, f1)
    if H:
        cl = [float(r["climb"]) for r in H]; al = [float(r["alt"]) for r in H]; th = [float(r["throttle"]) for r in H]
        print(f"  EKF climb: min {min(cl):+.2f} max {max(cl):+.2f} med {st.median(cl):+.2f}  | alt {min(al):.2f}..{max(al):.2f}  | throttle% med {st.median(th):.0f}")
    P = w(pr, f0 - 3000, f1)
    if P:
        p = [float(r["press_abs"]) for r in P]
        print(f"  baro: {p[0]:.2f} -> min {min(p):.2f}  (subida max ~{(p[0]-min(p))*8.3:.1f} m)")
    R = w(rc, f0, f1)
    if R:
        y = [int(r["chan4_raw"]) for r in R]; t = [int(r["chan3_raw"]) for r in R]
        print(f"  RC4 yaw med {st.median(y)}  RC3 gas med {st.median(t)}  max {max(t)}")
    B = w(sy, f0, f1)
    if B:
        bv = [int(r["voltage_battery"]) / 1000 for r in B]; bi = [int(r["current_battery"]) / 100 for r in B]
        print(f"  bateria {max(bv):.2f} -> min {min(bv):.2f} V   corriente med {st.median(bi):.1f} A max {max(bi):.1f} A")
