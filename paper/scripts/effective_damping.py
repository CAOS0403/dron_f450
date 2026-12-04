"""Effective damping and phase margin of the outer loops with the identified plants.
Vertical: v_cmd = Kpos (h_ref - h), plant v/v_cmd = K e^{-Ts} / (tau s + 1), h' = v.
Horizontal: a_cmd = Kp e + Kd e' + Ki int(e), plant a/a_cmd = K e^{-Ts} / (tau s + 1), e'' = a.
Delay by a 4th-order Pade approximant; 'effective zeta' = damping of the dominant closed-loop pair.
Plant values: simulacion/resultados_offline/campana_B6_calibracion.md (vertical, flight: T 0.30,
tau 0.33, K 1.25) and the design model of the horizontal loop (T 0.17, tau 0.20, K 1.2)."""
import numpy as np
from numpy.polynomial import polynomial as P

def pade(T, n=4):
    from math import factorial
    c = [factorial(2 * n - k) * factorial(n) / (factorial(2 * n) * factorial(k) * factorial(n - k)) for k in range(n + 1)]
    num = [c[k] * (-T) ** k for k in range(n + 1)]
    den = [c[k] * (T) ** k for k in range(n + 1)]
    return np.array(num), np.array(den)   # ascending powers

def analyse(Lnum, Lden):
    cl = P.polyadd(Lden, Lnum)
    r = np.roots(cl[::-1])
    cx = [z for z in r if abs(z.imag) > 1e-6]
    dom = max(cx, key=lambda z: z.real) if cx else max(r, key=lambda z: z.real)
    zeta = -dom.real / abs(dom) if abs(dom.imag) > 1e-6 else 1.0
    w = np.logspace(-2, 2, 20000)
    s = 1j * w
    L = np.polyval(Lnum[::-1], s) / np.polyval(Lden[::-1], s)
    i = np.argmin(abs(abs(L) - 1))
    pm = 180 + np.degrees(np.angle(L[i]))
    return zeta, abs(dom), pm, w[i], max(z.real for z in r)

def vertical(Kpos, K=1.25, T=0.30, tau=0.33):
    pn, pd = pade(T)
    num = P.polymul(pn, [Kpos * K])
    den = P.polymul(pd, P.polymul([1, tau], [0, 1]))
    return analyse(num, den)

def horizontal(wn=1.0, zeta=0.9, ki=0.3, K=1.2, T=0.17, tau=0.20):
    Kp, Kd = wn ** 2, 2 * zeta * wn
    pn, pd = pade(T)
    num = P.polymul(pn, P.polymul([ki, Kp, Kd], [K]))
    den = P.polymul(pd, P.polymul([1, tau], [0, 0, 0, 1]))
    return analyse(num, den)

for kp in (1.22, 0.8):
    z, wnd, pm, wc, re = vertical(kp)
    print(f"vertical Kpos {kp}: effective zeta {z:.2f}, |p| {wnd:.2f} rad/s, PM {pm:.1f} deg at {wc:.2f} rad/s")
for wn in (1.0, 1.1):
    z, wnd, pm, wc, re = horizontal(wn)
    print(f"horizontal wn {wn}, zeta 0.9, Ki 0.3: effective zeta {z:.2f}, PM {pm:.1f} deg at {wc:.2f} rad/s")
z, _, pm, _, _ = horizontal(1.0, ki=0.0)
print(f"horizontal wn 1.0 without integral: PM {pm:.1f}")
