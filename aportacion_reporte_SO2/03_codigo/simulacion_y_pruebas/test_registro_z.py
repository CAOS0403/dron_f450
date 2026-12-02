#!/usr/bin/env python3
"""Prueba del modo registrar y del estimador OscZ con una plataforma simulada que oscila en altura.
Dron: respuesta vertical identificada (retraso 0.3 s + 0.8 s), con vaiven lento propio. Uso: python3 test_registro_z.py [amp] [frec]"""
import math, sys
import numpy as np
from pdff import PDFF
from registro_logic import CfgReg, Registrador
amp = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15
frec = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
rng = np.random.default_rng(0); DT = 1 / 55
reg = Registrador(CfgReg(), PDFF(kp=2.0, kd=1.5, max_deg=7))
zd, vz, wz = 1.25, 0.0, 0.0; vbuf = [0.0] * int(0.3 / DT)
reg.reset(0.0, zd)
t, hist = 0.0, []
alt_f, vz_f = zd, 0.0
while t < 110:
    zp = amp * math.sin(2 * math.pi * frec * t + 1.0) + 0.02 * math.sin(2 * math.pi * 2 * frec * t)   # con algo de 2o armonico
    alt = zd - zp + rng.normal(0, 0.003)
    new = alt_f + 0.4 * (alt - alt_f); vz_f += 0.3 * ((new - alt_f) / DT - vz_f); alt_f = new
    e = rng.normal(0, 0.02, 2)
    roll, pitch, thr, land, _ = reg.update(t, e, alt_f, vz_f)
    assert not land
    vcmd = (thr - 0.5) * 2 * (2.5 if thr > 0.5 else 1.5)
    vbuf.append(vcmd); vd = vbuf.pop(0)
    wz += DT / 3.0 * (-wz) + math.sqrt(2 * DT / 3.0) * 0.05 * rng.normal()
    vz += DT / 0.8 * (vd + wz - vz); zd += vz * DT
    hist.append((t, reg.fase, alt, zd, zp, reg.osc.ok, reg.osc.f, reg.osc.amp, reg.pred(t, alt_f, 0.5), reg.pred(t, alt_f, 1.0), reg.v_cmd))
    t += DT
H = np.array([(h[0], h[2], h[3], h[4], h[5], h[6], h[7], h[8], h[9], h[10]) for h in hist], float); fa = np.array([h[1] for h in hist])
print(f"pad real: +/-{amp} m a {frec} Hz")
for f in dict.fromkeys(fa):
    m = fa == f
    print(f"  {f:10s} {H[m, 0][0]:6.1f}-{H[m, 0][-1]:6.1f} s  altura dron {H[m, 2].min():.2f}-{H[m, 2].max():.2f} m  camara-pad {H[m, 1].min():.2f}-{H[m, 1].max():.2f} m")
m = (fa == "HOVER1") & (H[:, 4] == 1)
print(f"estimador en HOVER1: frec {np.median(H[m, 5]):.2f} Hz  amplitud {np.median(H[m, 6]):.3f} m")
for k, hz in ((7, 0.5), (8, 1.0)):
    n = int(hz / DT); pred = H[:-n, k]; real = H[n:, 1]; mm = m[:-n] & m[n:] & ~np.isnan(pred)
    print(f"  prediccion a {hz} s: error rms {np.sqrt(np.mean((pred[mm] - real[mm]) ** 2)) * 100:.1f} cm (oscilacion rms {np.std(real[mm]) * 100:.1f} cm)")
