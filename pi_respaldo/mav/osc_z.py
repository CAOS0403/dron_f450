"""Estimador de la oscilacion vertical del pad a partir de la altura que mide la camara.

Ajusta  alt(t) = c + d*t + a*sin(2*pi*f*t) + b*cos(2*pi*f*t)  sobre los ultimos `win` segundos,
buscando f entre fmin y fmax (0.06-0.80 Hz). El vaiven muy lento del dron lo absorben c y d.
Solo estima y predice: no manda nada.
"""
import math
from collections import deque

import numpy as np


class OscZ:
    # fmin 0.12 -> 0.06 (2026-11-19): la plataforma oscila a ~0.126 Hz y el ajuste se quedaba pegado en 0.12
    def __init__(self, win=10.0, fmin=0.06, fmax=0.80, df=0.01, cada=0.3, dec=3):
        self.win, self.cada, self.dec = win, cada, dec
        self.fs = np.arange(fmin, fmax + 1e-9, df)
        self.buf = deque()
        self.n = 0
        self.t_fit = -1e9
        self.ok = False
        self.f = self.amp = self.r2 = self.c = self.d = self.a = self.b = 0.0
        self.t0 = 0.0

    def add(self, t, alt):
        self.n += 1
        if self.n % self.dec == 0:
            self.buf.append((t, alt))
            while self.buf and t - self.buf[0][0] > self.win:
                self.buf.popleft()
        if t - self.t_fit >= self.cada:
            self.t_fit = t
            self._fit()

    def _fit(self):
        if len(self.buf) < 40 or self.buf[-1][0] - self.buf[0][0] < 0.6 * self.win:
            self.ok = False
            return
        tt = np.array([x[0] for x in self.buf]); y = np.array([x[1] for x in self.buf])
        self.t0 = tt[0]
        x = tt - self.t0
        A0 = np.column_stack([np.ones_like(x), x])
        var = float(np.var(y - A0 @ np.linalg.lstsq(A0, y, rcond=None)[0]))
        best = None
        for f in self.fs:
            w = 2 * math.pi * f * x
            A = np.column_stack([np.ones_like(x), x, np.sin(w), np.cos(w)])
            p, res, *_ = np.linalg.lstsq(A, y, rcond=None)
            e = float(np.mean((y - A @ p) ** 2))
            if best is None or e < best[0]:
                best = (e, f, p)
        e, f, p = best
        self.f, (self.c, self.d, self.a, self.b) = float(f), (float(v) for v in p)
        self.amp = float(math.hypot(self.a, self.b))
        self.r2 = 1.0 - e / var if var > 1e-9 else 0.0
        self.ok = True

    def osc(self, t):
        """Parte oscilante (m) en el tiempo t: altura relativa menos su media. Positivo = pad mas abajo."""
        if not self.ok:
            return 0.0
        w = 2 * math.pi * self.f * (t - self.t0)
        return self.a * math.sin(w) + self.b * math.cos(w)

    def vel(self, t):
        if not self.ok:
            return 0.0
        k = 2 * math.pi * self.f
        w = k * (t - self.t0)
        return k * (self.a * math.cos(w) - self.b * math.sin(w))

    def pred(self, t):
        """Altura relativa predicha en t (m)."""
        return self.c + self.d * (t - self.t0) + self.osc(t) if self.ok else float("nan")
