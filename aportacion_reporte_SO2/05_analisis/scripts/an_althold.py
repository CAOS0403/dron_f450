import csv, sys, statistics as st
d = sys.argv[1]
def rows(n):
    try: return list(csv.DictReader(open(f"{d}/{n}.csv")))
    except Exception: return []
ev = list(csv.reader(open(f"{d}/eventos.csv")))
segs, a = [], None
for r in ev:
    if len(r) > 4 and r[3] == "modo" and r[4].endswith("-> ALT_HOLD"): a = float(r[2])
    if len(r) > 4 and r[3] == "modo" and r[4].startswith("ALT_HOLD ->") and a is not None: segs.append((a, float(r[2]))); a = None
pr = rows("SCALED_PRESSURE"); hud = rows("VFR_HUD"); rc = rows("RC_CHANNELS"); vb = rows("VIBRATION"); sv = rows("SERVO_OUTPUT_RAW")
def w(rs, t0, t1): return [r for r in rs if r.get("tb_ms") and t0 <= float(r["tb_ms"]) <= t1]
for t0, t1 in segs:
    dur = (t1 - t0) / 1000
    P = w(pr, t0, t1)
    if not P: continue
    p = [float(r["press_abs"]) for r in P]
    alt = [(p[0] - x) * 8.43 for x in p]          # m relativos al inicio del ALT_HOLD (baro crudo)
    # suavizar 1 s
    k = max(1, len(alt) // max(1, int(dur)))
    sm = [st.mean(alt[i:i + k]) for i in range(0, len(alt) - k + 1, k)]
    R = w(rc, t0, t1); thr = [int(r["chan3_raw"]) for r in R]
    cen = [x for x in thr if 1400 <= x <= 1600]
    H = w(hud, t0, t1); cl = [float(r["climb"]) for r in H]
    V = w(vb, t0, t1)
    print(f"\n=== ALT_HOLD {dur:.1f} s")
    print(f"  altura (baro, suavizada 1 s): min {min(sm):+.2f}  max {max(sm):+.2f}  rango {max(sm)-min(sm):.2f} m   final {sm[-1]:+.2f} m")
    print(f"  gas RC3: med {st.median(thr):.0f}  min {min(thr)}  max {max(thr)}   % tiempo en zona central 1400-1600: {100*len(cen)/len(thr):.0f}%")
    if cl: print(f"  EKF climb: med {st.median(cl):+.2f}  p5 {sorted(cl)[len(cl)//20]:+.2f}  p95 {sorted(cl)[len(cl)*19//20]:+.2f}")
    if V:
        z = [float(r["vibration_z"]) for r in V]
        print(f"  vib z med {st.median(z):.1f}  p95 {sorted(z)[len(z)*19//20]:.1f}   clipping +{int(V[-1]['clipping_0'])-int(V[0]['clipping_0'])}")
    S = w(sv, t0, t1)
    if S:
        mm = st.mean(st.mean(int(r["servo%d_raw" % i]) for i in range(1, 5)) for r in S)
        print(f"  PWM medio motores {mm:.0f}  (fraccion {(mm-1017)/(2021-1017):.2f})")
