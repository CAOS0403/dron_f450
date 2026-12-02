"""Compara lo que mando hover_1m (log del script) con lo que la Pixhawk tomo como objetivo (ATTITUDE_TARGET del grabador)."""
import csv, math, os, statistics as st
G = os.path.expanduser("~/grabador_vuelo/datos/sesion_040")
H = os.path.expanduser("~/mav/logs/hover_20261023_005047.csv")
at = [r for r in csv.DictReader(open(f"{G}/ATTITUDE_TARGET.csv")) if r["tb_ms"]]
hb = list(csv.reader(open(f"{G}/eventos.csv")))
g0 = [float(r[2]) for r in hb if len(r) > 4 and "-> GUIDED_NOGPS" in r[4]][0]
g1 = [float(r[2]) for r in hb if len(r) > 4 and r[4].startswith("GUIDED_NOGPS ->")][0]
def q2e(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    return math.degrees(roll), math.degrees(pitch)
T = [(float(r["tb_ms"]), *q2e(float(r["q_0"]), float(r["q_1"]), float(r["q_2"]), float(r["q_3"]))) for r in at if g0 <= float(r["tb_ms"]) <= g1]
S = [r for r in csv.DictReader(open(H)) if r["sending"] == "1"]
print("GUIDED_NOGPS duro %.1f s; objetivos FC: %d; comandos del script: %d" % ((g1 - g0) / 1000, len(T), len(S)))
# alinear por orden temporal: ambos cubren el mismo tramo
n = min(len(T), len(S))
print(" t     script roll/pitch   ->  FC objetivo roll/pitch")
for k in range(0, len(S), max(1, len(S) // 12)):
    s = S[k]; f = T[min(len(T) - 1, int(k * len(T) / len(S)))]
    print("%5.2f   %+5.1f / %+5.1f        ->   %+5.1f / %+5.1f" % ((f[0] - g0) / 1000, float(s["roll_cmd"]), float(s["pitch_cmd"]), f[1], f[2]))
