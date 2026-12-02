import csv, sys, glob, os, statistics as st
d = sys.argv[1]
def rows(n):
    p = f"{d}/{n}.csv"
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []
hb = rows("HEARTBEAT"); hud = rows("VFR_HUD"); sv = rows("SERVO_OUTPUT_RAW"); rc = rows("RC_CHANNELS"); at = rows("ATTITUDE_TARGET")
ev = list(csv.reader(open(f"{d}/eventos.csv")))
for r in ev:
    if len(r) > 3 and r[3] in ("armado", "desarmado", "modo"):
        print("EV", r[1], r[2], r[3], r[4] if len(r) > 4 else "")
# ventana alrededor de GUIDED_NOGPS
modos = [r for r in ev if len(r) > 4 and "GUIDED" in r[4]]
if not modos:
    print("sin GUIDED en eventos"); sys.exit()
t0 = float(modos[0][2])  # tb_ms
print("GUIDED en tb_ms", t0)
def win(rs, a, b): return [r for r in rs if r.get("tb_ms") and t0 + a <= float(r["tb_ms"]) <= t0 + b]
print("t(s)  modo  thr%  climb  alt  | RC3 | M1..M4 | AT thrust")
H = win(hud, -4000, 4000)
for h in H[::10]:
    t = float(h["tb_ms"])
    def near(rs):
        c = [r for r in rs if r.get("tb_ms") and abs(float(r["tb_ms"]) - t) < 40]
        return c[0] if c else None
    s = near(sv); r = near(rc); a = near(at)
    print("%+5.2f thr%s climb%+.2f alt%.2f | RC3 %s | %s | %s" % ((t - t0) / 1000, h["throttle"], float(h["climb"]), float(h["alt"]),
          r["chan3_raw"] if r else "-", [int(s["servo%d_raw" % i]) for i in range(1, 5)] if s else "-",
          round(float(a["thrust"]), 3) if a else "-"))
# hover estable en STABILIZE despues (5-12 s)
S = win(sv, 6000, 14000)
if S:
    m = [st.mean(int(r["servo%d_raw" % i]) for i in range(1, 5)) for r in S]
    print("PWM medio en STABILIZE despues (6-14 s):", round(st.mean(m)), " -> fraccion", round((st.mean(m) - 1017) / (2021 - 1017), 3))
P = win(hud, 6000, 14000)
if P: print("throttle% medio 6-14 s:", round(st.mean(float(r["throttle"]) for r in P), 1), "climb medio", round(st.mean(float(r["climb"]) for r in P), 2))
