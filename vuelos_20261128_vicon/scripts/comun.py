"""Carga y limpieza de los vuelos Vicon (dron + base)."""
import numpy as np, glob, os

def _limpiar(t, P, vmax=5.0):
    P = P.copy().astype(float)
    malo = (P[:, :3] == 0).all(1)
    P[malo] = np.nan
    # quitar saltos imposibles (intercambio de marcadores)
    ok = np.where(~malo)[0]
    if len(ok) > 2:
        q = P[ok, :3]
        v = np.linalg.norm(np.diff(q, axis=0), axis=1) / np.maximum(np.diff(t[ok]), 1e-3)
        salto = np.r_[False, v > vmax]
        P[ok[salto]] = np.nan
    return P

def _interp(tg, t, P, gap_max):
    out = np.full((len(tg), P.shape[1]), np.nan)
    ok = ~np.isnan(P[:, 0])
    if ok.sum() < 2:
        return out
    to, Po = t[ok], P[ok]
    for j in range(P.shape[1]):
        out[:, j] = np.interp(tg, to, Po[:, j])
    # anular huecos más largos que gap_max
    idx = np.searchsorted(to, tg)
    idx = np.clip(idx, 1, len(to) - 1)
    hueco = (to[idx] - to[idx - 1]) > gap_max
    fuera = (tg < to[0]) | (tg > to[-1])
    out[hueco | fuera] = np.nan
    return out

def suavizar(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    y = x.copy()
    m = ~np.isnan(x)
    xs = np.where(m, x, 0.0)
    num = np.convolve(xs, k, 'same'); den = np.convolve(m.astype(float), k, 'same')
    y = np.where(den > 0.5, num / np.maximum(den, 1e-9), np.nan)
    return y

def cargar(f, fs=50.0, gap_dron=0.5, gap_base=1.5):
    d = np.load(f)
    t0 = min(d['dron_t'][0], d['base_t'][0])
    td, tb = d['dron_t'] - t0, d['base_t'] - t0
    Pd, Pb = _limpiar(td, d['dron_p']), _limpiar(tb, d['base_p'])
    tg = np.arange(0, max(td[-1], tb[-1]), 1 / fs)
    D = _interp(tg, td, Pd, gap_dron)
    B = _interp(tg, tb, Pb, gap_base)
    nombre = os.path.basename(f).replace('.npz', '')
    return dict(nombre=nombre, t=tg, dron=D, base=B,
                raw=dict(td=td, Pd=Pd, tb=tb, Pb=Pb),
                valid_dron=float(np.mean(~np.isnan(Pd[:, 0]))),
                valid_base=float(np.mean(~np.isnan(Pb[:, 0]))))

def archivos(carpeta):
    return sorted(glob.glob(os.path.join(carpeta, '*.npz')))

def yaw(q):
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

def rpy(q):
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    return roll, pitch, yaw(q)
