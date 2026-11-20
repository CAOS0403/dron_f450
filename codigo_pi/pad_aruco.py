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

    def detect_v1(self, gray, tolerant=True):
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

    # ---- version rapida (2026-11-13): con el anillo de 8 marcadores la v1 tardaba ~23 ms por cuadro ----
    def _fast(self):
        if not hasattr(self, "det_fast"):
            prm = cv2.aruco.DetectorParameters()
            prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            prm.adaptiveThreshWinSizeMin = prm.adaptiveThreshWinSizeMax = 13     # un solo umbral: marcadores chicos
            self.det_fast = cv2.aruco.ArucoDetector(self.det.getDictionary(), prm)
            prm2 = cv2.aruco.DetectorParameters()                               # imagen a la mitad: marcadores grandes
            self.det_half = cv2.aruco.ArucoDetector(self.det.getDictionary(), prm2)
        return self.det_fast, self.det_half

    def detect(self, gray, tolerant=True):
        """Devuelve (corners, ids) como detectMarkers, con ids unicos.

        Pasada A: imagen completa con un solo umbral (rapida; ve los chicos: ID 2 y anillo, y el ID 1 si esta lejos).
        Pasada B (solo si falta el ID 1): imagen a la mitad con los chicos tapados; las esquinas del ID 1
        se afinan despues en la imagen completa. Si la A no ve nada, se usa el detector completo de antes.
        """
        fast, half = self._fast()
        cA, idsA, _ = fast.detectMarkers(gray)
        found = {int(i): c for c, i in zip(cA, idsA.flatten())} if idsA is not None else {}
        if 1 not in found:
            small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            if found:
                white = int(np.percentile(small[::8, ::8], 98))
                for c in found.values():
                    q = c.reshape(4, 2) * 0.5
                    ctr = q.mean(0)
                    cv2.fillConvexPoly(small, ((q - ctr) * 1.3 + ctr).astype(np.int32), white)
            cB, idsB, rejB = half.detectMarkers(small)
            cand = None
            if idsB is not None:
                for c, i in zip(cB, idsB.flatten()):
                    if int(i) == 1:
                        cand = c
                    elif int(i) not in found and cv2.contourArea(c.reshape(4, 2)) > 30 * 30:
                        found[int(i)] = self._refine(gray, c * 2.0 + 0.5)
            if cand is None and tolerant:
                for q in sorted(rejB, key=lambda r: -cv2.contourArea(r.reshape(4, 2)))[:3]:
                    if cv2.contourArea(q.reshape(4, 2)) < 20 * 20:
                        break
                    if (c := self._decode_tolerant(small, q, 1)) is not None:
                        cand = c
                        break
            if cand is not None:
                found[1] = self._refine(gray, cand * 2.0 + 0.5)
        if not found:
            return self.detect_v1(gray, tolerant)
        ids = sorted(found)
        return tuple(found[i] for i in ids), np.array(ids, np.int32).reshape(-1, 1)

    @staticmethod
    def _refine(gray, c):
        """Afina en la imagen completa unas esquinas halladas a media resolucion."""
        q = np.ascontiguousarray(c.reshape(-1, 1, 2), np.float32)
        lado = float(np.linalg.norm(q[0, 0] - q[1, 0]))
        w = int(max(3, min(7, lado / 12)))
        cv2.cornerSubPix(gray, q, (w, w), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        return q.reshape(1, 4, 2)
