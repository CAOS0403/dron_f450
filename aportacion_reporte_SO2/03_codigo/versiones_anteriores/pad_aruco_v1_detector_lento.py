"""Deteccion del pad anidado: ID 2 (20 mm) va dentro de una celda del ID 1 (180 mm).

El borde negro del chico cae en una celda blanca del grande, el detector lee mal ese bit
y descarta el ID 1. Solucion: primera pasada normal, se tapan con blanco los marcadores
encontrados y se hace una segunda pasada para el grande.
"""
import cv2
import numpy as np

SIZES = {1: 0.18, 2: 0.02}   # lado del cuadro negro exterior (m), segun la hoja del pad


class PadDetector:
    def __init__(self, dict_name="DICT_4X4_50"):
        prm = cv2.aruco.DetectorParameters()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name)), prm)

    def _decode_tolerant(self, gray, quad, want_id, max_bad=2):
        """Lee un candidato rechazado como 6x6 celdas y lo acepta como want_id si difiere en <= max_bad
        celdas internas (el chico anidado mancha una). Devuelve las esquinas en el orden de ArUco o None."""
        n, cell = 6, 12
        dst = np.array([[0, 0], [n * cell - 1, 0], [n * cell - 1, n * cell - 1], [0, n * cell - 1]], np.float32)
        H = cv2.getPerspectiveTransform(quad.reshape(4, 2).astype(np.float32), dst)
        w = cv2.warpPerspective(gray, H, (n * cell, n * cell))
        _, w = cv2.threshold(w, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        m = cell // 4
        grid = np.array([[w[r * cell + m:(r + 1) * cell - m, k * cell + m:(k + 1) * cell - m].mean() > 127
                          for k in range(n)] for r in range(n)], np.uint8)          # 1 = blanco
        border = np.concatenate([grid[0], grid[-1], grid[:, 0], grid[:, -1]])
        if border.sum() > 2:                                                        # el borde debe ser negro
            return None
        ref = (self.det.getDictionary().generateImageMarker(want_id, n) > 127).astype(np.uint8)[1:-1, 1:-1]
        inner = grid[1:-1, 1:-1]
        for rot in range(4):
            if int((np.rot90(inner, rot) != ref).sum()) <= max_bad:
                # girar el orden de las esquinas para que coincida con el marcador
                return np.roll(quad.reshape(4, 2), -rot, axis=0).reshape(1, 4, 2).astype(np.float32)
        return None

    def detect(self, gray, tolerant=True):
        """Devuelve (corners, ids) como detectMarkers, con ids unicos."""
        c1, ids1, rej = self.det.detectMarkers(gray)
        found = {int(i): c for c, i in zip(c1, ids1.flatten())} if ids1 is not None else {}
        if found and 1 not in found:
            # 2a pasada: tapar los encontrados (el chico) y buscar el grande
            masked = gray.copy()
            white = int(np.percentile(gray, 98))
            for c in found.values():
                q = c.reshape(4, 2)
                ctr = q.mean(0)
                cv2.fillConvexPoly(masked, ((q - ctr) * 1.25 + ctr).astype(np.int32), white)
            c2, ids2, rej = self.det.detectMarkers(masked)
            if ids2 is not None:
                for c, i in zip(c2, ids2.flatten()):
                    found.setdefault(int(i), c)
        if tolerant and 1 not in found:
            # 3a pasada: el chico no se vio (muy alto): leer los candidatos grandes con tolerancia
            for q in sorted(rej, key=lambda r: -cv2.contourArea(r.reshape(4, 2)))[:3]:
                if cv2.contourArea(q.reshape(4, 2)) < 40 * 40:
                    break
                if (c := self._decode_tolerant(gray, q, 1)) is not None:
                    found[1] = c
                    break
        if not found:
            return (), None
        ids = sorted(found)
        return tuple(found[i] for i in ids), np.array(ids, np.int32).reshape(-1, 1)
