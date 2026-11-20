"""Pad con varios ArUcos: ID 1 (180 mm) al centro, ID 2 (20 mm) anidado y un anillo de IDs 10-17 (30 mm).

El "marco del pad" es el del ID 1: origen en su centro, x hacia su lado derecho, y hacia arriba,
z saliendo del papel. pad_layout.json guarda las 4 esquinas de cada marcador en ese marco (m),
medidas con la camara por calibrar_pad.py, asi que no importa si quedaron chuecos al pegarlos.

PadPose.estimate() junta las esquinas de TODOS los marcadores visibles y resuelve una sola pose
del pad: con ver cualquiera se sabe donde esta el centro. La ambiguedad de inclinacion de los
marcadores chicos se resuelve con la actitud del dron (el pad esta horizontal).
"""
import json
import math
import os

import cv2
import numpy as np

LAYOUT_PATH = os.path.expanduser("~/mav/pad_layout.json")
SIZES = {1: 0.18, 2: 0.02, **{i: 0.03 for i in range(10, 18)}}


def square(side):
    h = side / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)   # orden de esquinas de ArUco


def side_px(c):
    q = np.asarray(c).reshape(4, 2)
    return float(np.mean([np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4)]))


def level_down(vec_cam, roll, pitch, cam_yaw_deg):
    """Componente 'abajo' de un vector de camara en el marco nivelado (mismo calculo que pdff.cam_to_level)."""
    x, y, z = vec_cam
    c, s = math.cos(math.radians(cam_yaw_deg)), math.sin(math.radians(cam_yaw_deg))
    fwd, right = -y, x
    v = np.array([c * fwd - s * right, s * fwd + c * right, z])
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    R_roll = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    R_pitch = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return float((R_pitch @ R_roll @ v)[2])


def load_layout(path=LAYOUT_PATH):
    if not os.path.exists(path):
        return None
    d = json.load(open(path))
    return {int(k): np.array(v, np.float64) for k, v in d["esquinas_m"].items()}


def save_layout(layout, path=LAYOUT_PATH, extra=None):
    d = {"marco": "ID 1: origen en su centro, x derecha, y arriba, z hacia la camara (m)",
         "esquinas_m": {str(k): np.round(v, 5).tolist() for k, v in sorted(layout.items())}}
    d.update(extra or {})
    json.dump(d, open(path, "w"), indent=1)


class PadPose:
    def __init__(self, K, dist, layout, min_px=20.0):
        self.K, self.dist, self.layout, self.min_px = K, dist, layout, min_px

    def estimate(self, corners, ids, roll=0.0, pitch=0.0, cam_yaw_deg=180.0):
        """Devuelve (tvec del centro del pad en la camara, R pad->camara, ids usados, error px) o None."""
        if ids is None:
            return None
        obj, img, used = [], [], []
        for c, i in zip(corners, np.asarray(ids).flatten()):
            i = int(i)
            if i in self.layout and side_px(c) >= self.min_px:
                o = self.layout[i].copy()
                o[:, 2] = 0.0                                   # el pad es plano
                obj.append(o); img.append(np.asarray(c, np.float64).reshape(4, 2)); used.append(i)
        if not used:
            return None
        obj, img = np.concatenate(obj), np.concatenate(img)
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE)
        except cv2.error:
            return None
        best = None
        for k in range(n):
            R = cv2.Rodrigues(rvecs[k])[0]
            t = tvecs[k].flatten()
            if t[2] <= 0:
                continue
            # la normal del pad (z del pad) debe apuntar hacia arriba: 'abajo' lo mas negativo posible
            up = -level_down(R[:, 2], roll, pitch, cam_yaw_deg)
            err = float(np.ravel(errs[k])[0]) if errs is not None else 0.0
            score = up - 0.02 * err
            if best is None or score > best[0]:
                best = (score, t, R, err, up)
        if best is None or best[4] < 0.85:                      # ninguna solucion deja el pad casi horizontal
            return None
        return best[1], best[2], used, best[3]


def calibrate(frames, K, dist, min_px=20.0, min_obs=15):
    """frames: lista de (corners, ids). Usa los cuadros donde se ve el ID 1 y proyecta las esquinas de
    los demas sobre el plano del ID 1 (rayo de camara ∩ plano). Devuelve (layout, resumen)."""
    acc = {}
    for corners, ids in frames:
        if ids is None:
            continue
        d = {int(i): np.asarray(c, np.float64).reshape(4, 2) for c, i in zip(corners, np.asarray(ids).flatten())}
        if 1 not in d or side_px(d[1]) < 80:
            continue
        ok, rvec, tvec = cv2.solvePnP(square(SIZES[1]), d[1], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        R1, t1 = cv2.Rodrigues(rvec)[0], tvec.flatten()
        n = R1[:, 2]
        for i, q in d.items():
            if i == 1 or i not in SIZES or side_px(q) < min_px:
                continue
            rays = cv2.undistortPoints(q.reshape(-1, 1, 2), K, dist).reshape(4, 2)
            pts = []
            for u, v in rays:
                dvec = np.array([u, v, 1.0])
                X = dvec * (n @ t1) / (n @ dvec)
                pts.append(R1.T @ (X - t1))
            acc.setdefault(i, []).append(np.array(pts))
    layout, resumen = {1: square(SIZES[1])}, {}
    for i, lst in sorted(acc.items()):
        a = np.array(lst)
        if len(a) < min_obs:
            resumen[i] = dict(n=len(a), ok=False)
            continue
        med = np.median(a, axis=0)
        med[:, 2] = 0.0
        lado = float(np.mean([np.linalg.norm(med[k] - med[(k + 1) % 4]) for k in range(4)]))
        layout[i] = med
        resumen[i] = dict(n=len(a), ok=True, centro_mm=(med[:, :2].mean(0) * 1000).round(1).tolist(),
                          dist_centro_mm=round(float(np.linalg.norm(med[:, :2].mean(0)) * 1000), 1),
                          lado_mm=round(lado * 1000, 1), lado_esperado_mm=SIZES[i] * 1000,
                          ruido_mm=round(float(np.std(a[:, :, :2], axis=0).mean() * 1000), 2))
    return layout, resumen
