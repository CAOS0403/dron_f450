import os, sys, cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/aruco"))
from pad_aruco import PadDetector, SIZES
g = cv2.imread(os.path.expanduser("~/calib_20261110/diag_raw_88cm.png"), 0)
cal = np.load(os.path.expanduser("~/aruco/calib.npz")); K, dist = cal["K"], cal["dist"]
pd = PadDetector()

def pose(c, i, Kx):
    h = SIZES[i] / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, r, t = cv2.solvePnP(obj, c.reshape(4, 2), Kx, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return np.round(t.flatten(), 3).tolist()

c, ids = pd.detect(g)
print("completo:", [(int(i), pose(cc, int(i), K)) for cc, i in zip(c, ids.flatten())])
exact = dict(zip(ids.flatten().tolist(), c))
# forzar la 3a pasada tapando el chico con NEGRO (como si no se detectara)
g2 = g.copy()
q = exact[2].reshape(4, 2); ctr = q.mean(0)
cv2.fillConvexPoly(g2, ((q - ctr) * 0.9 + ctr).astype(np.int32), 30)
c3, ids3 = pd.detect(g2)
print("3a pasada:", [(int(i), pose(cc, int(i), K)) for cc, i in zip(c3, ids3.flatten())] if ids3 is not None else None)
if ids3 is not None and 1 in ids3.flatten():
    t = dict(zip(ids3.flatten().tolist(), c3))[1]
    print("diferencia de esquinas vs exacta (px):", np.abs(t.reshape(4, 2) - exact[1].reshape(4, 2)).max().round(1))
# simular el doble de altura: imagen a la mitad
for f in (2, 3):
    s = cv2.resize(g, None, fx=1 / f, fy=1 / f, interpolation=cv2.INTER_AREA)
    Ks = K.copy(); Ks[:2] /= f
    cs, idss = pd.detect(s)
    print(f"altura x{f}:", [(int(i), pose(cc, int(i), Ks)) for cc, i in zip(cs, idss.flatten())] if idss is not None else None)
