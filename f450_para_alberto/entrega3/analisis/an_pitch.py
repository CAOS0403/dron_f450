import csv, sys, math, statistics as st
d = sys.argv[1]
def rows(n): return list(csv.DictReader(open(f"{d}/{n}.csv")))
rc = rows("RC_CHANNELS"); at = rows("ATTITUDE"); tg = rows("ATTITUDE_TARGET")
import bisect
ta = [float(r["tb_ms"]) for r in at if r["tb_ms"]]
at = [r for r in at if r["tb_ms"]]
def near(t):
    i = bisect.bisect_left(ta, t)
    return at[min(i, len(at) - 1)]
pairs = []
for r in rc:
    if not r["tb_ms"] or int(r["chan3_raw"]) < 1300: continue
    a = near(float(r["tb_ms"]))
    pairs.append((int(r["chan2_raw"]), math.degrees(float(a["pitch"])), int(r["chan1_raw"]), math.degrees(float(a["roll"]))))
print("muestras con gas:", len(pairs))
for lo, hi in ((900, 1400), (1400, 1470), (1470, 1560), (1560, 1630), (1630, 2100)):
    s = [p for p in pairs if lo <= p[0] < hi]
    if s: print(f"RC2 {lo}-{hi}: n={len(s):4d}  pitch medio {st.mean(p[1] for p in s):+5.1f} deg")
for lo, hi in ((900, 1400), (1400, 1470), (1470, 1560), (1560, 1630), (1630, 2100)):
    s = [p for p in pairs if lo <= p[2] < hi]
    if s: print(f"RC1 {lo}-{hi}: n={len(s):4d}  roll medio {st.mean(p[3] for p in s):+5.1f} deg")
print("RC2 min/med/max", min(p[0] for p in pairs), st.median(p[0] for p in pairs), max(p[0] for p in pairs))
