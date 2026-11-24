#!/usr/bin/env python3
"""
Detector del pad CON ANILLO para el control de la simulacion (aterrizaje_pd_ff.py).

Agregado en el F450 (19 nov 2026) para probar este paquete con el pad actual: ID 1 (18 cm) al
centro, ID 2 (2 cm) anidado y el anillo de IDs 10-17 (30 mm), con las posiciones medidas por
calibrar_pad.py (pad_layout_20261119.json, marco del ID 1: origen en su centro, x derecha,
y arriba, z hacia la camara).

Cumple el contrato de DetectorPad.detectar(gris) (README del paquete, seccion 2.1):
  - Si NO se ve ningun marcador del anillo, devuelve EXACTAMENTE lo mismo que DetectorPad
    (ID 1 / ID 2 solos, como se probo en la simulacion).
  - Si se ve al menos un marcador del anillo, agrega al principio de la lista una deteccion
    combinada: una sola pose del pad con las esquinas de TODOS los marcadores visibles
    (solvePnP IPPE plano). punto_cv = centro del ID 1 (mismo punto fisico de aterrizaje).
    Asi, con el ID 1 fuera de la imagen (cerca del pad o con error lateral) el control sigue
    viendo el centro gracias al anillo.
  - Si la combinada sale mal (error de reproyeccion > ERR_MAX_PX o pad muy inclinado
    respecto a la camara), se descarta y queda el comportamiento original.

No modifica ningun archivo del paquete: real/aterrizaje_f450.py reemplaza
aterrizaje_pd_ff.DetectorPad por esta clase (por defecto desde el 23 nov; --sin-anillo no).

Cambios del 23 nov 2026 (noche), por los vuelos 121-132: con el pad a 0.35-0.6 m el ID 1 se
pierde un tercio de los cuadros (el ID 2 anidado le estorba) y el control alternaba entre la
pose del ID 1 y la del ID 2 solo (40-60 px), con saltos de altura de 2.4 cm (mediana) y hasta
6.5-8.7 cm (p90); los abortos de 111144 y 112930 coinciden con ese cambio.
  - La pose combinada se calcula con 2 o mas marcadores del layout (antes hacia falta uno del
    anillo): con ID 1 + ID 2 tambien sale una sola pose.
  - Los lados de los marcadores de las poses simples son los del layout medido (ID 2: 19.44 mm
    en vez de 20; inflaba la altura un 3 %).
  - Correccion de escala del ID 2 solo: mientras se ven el ID 2 y una referencia (combinada o
    ID 1), se promedia la razon de distancias referencia / ID 2; cuando queda solo el ID 2, su
    pose se escala con esa razon (acotada a +-ESCALA_MAX), para que la altura no salte.
"""
import json
import os

import cv2
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(os.path.dirname(AQUI), "scripts")
LAYOUT_DEFECTO = os.path.join(AQUI, "pad_layout_20261119.json")

import sys  # noqa: E402
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)
from vision_pad import DetectorPad  # noqa: E402

IDS_ANILLO = tuple(range(10, 18))
ERR_MAX_PX = 3.0        # error RMS de reproyeccion maximo de la pose combinada
NORMAL_MIN = 0.80       # cos del angulo entre la normal del pad y el eje de la camara (~37 grados)
MIN_MARCADORES = 2      # marcadores del layout para la pose combinada (antes: alguno del anillo)
ALFA_ESCALA = 0.1       # promedio exponencial de la razon de escala del ID 2 (por cuadro)
ESCALA_MAX = 0.12       # la correccion del ID 2 solo queda en 1 +- esto


def cargar_layout(ruta=LAYOUT_DEFECTO):
    with open(ruta) as f:
        d = json.load(f)
    lay = {}
    for k, v in d["esquinas_m"].items():
        a = np.array(v, np.float64).reshape(4, 3)
        a[:, 2] = 0.0                       # el pad es plano
        lay[int(k)] = a
    return lay


def lado_px(c):
    c = np.asarray(c, float).reshape(4, 2)
    return float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)))


class DetectorAnillo(DetectorPad):
    """DetectorPad + anillo de IDs 10-17 (pose combinada con todos los marcadores)."""

    def __init__(self, *args, layout=None, layout_ruta=None, **kw):
        super().__init__(*args, **kw)
        self.layout = layout if layout is not None else cargar_layout(layout_ruta or LAYOUT_DEFECTO)
        if not any(i in self.layout for i in IDS_ANILLO):
            raise SystemExit("El layout del pad no tiene marcadores del anillo (IDs 10-17).")
        self.n_combinada = 0         # cuadros con pose combinada
        self.n_rechazada = 0         # combinadas descartadas (error o inclinacion)
        self.n_id2_corregida = 0     # cuadros con solo el ID 2, escalado
        self.escala_id2 = 1.0        # razon distancia(referencia) / distancia(ID 2 solo)
        self.n_escala = 0
        # lados medidos (layout) en las poses simples; el centro del ID 2 ya viene de la config
        for i in (1, 2):
            if i in self.tabla and i in self.layout:
                lado_m = float(np.mean(np.linalg.norm(self.layout[i] - np.roll(self.layout[i], 1, axis=0), axis=1)))
                self.tabla[i] = (lado_m, self.tabla[i][1])

    # --- lo mismo que DetectorPad.detectar, pero con la lista cruda reutilizable ---
    def _lista_cruda(self, gris):
        esquinas, ids, _ = self._det(gris)
        lista = [] if ids is None else \
            [(int(idm), esquinas[k].reshape(4, 2).astype(np.float32))
             for k, idm in enumerate(ids.ravel().tolist())]
        if 1 in self.tabla and all(idm != 1 for idm, _ in lista):
            c1 = self._buscar_id1_reducido(gris)
            if c1 is not None:
                lista.append((1, c1))
        return lista

    def _simples(self, lista):
        """Detecciones de un solo marcador (ID 1 / ID 2), identico a DetectorPad.detectar."""
        salida = []
        for idm, c in lista:
            if idm not in self.tabla:
                continue
            lado, off = self.tabla[idm]
            s = lado / 2.0
            obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
            ok, rvec, tvec = cv2.solvePnP(obj, c, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            R, _ = cv2.Rodrigues(rvec)
            t = tvec.ravel()
            if t[2] <= 0.02:
                continue
            lp = lado_px(c)
            if lp < self.px_min:
                continue
            salida.append(dict(id=idm, lado_px=lp, esquinas=c, rvec=rvec, tvec=tvec, punto_cv=R @ off + t))
        salida.sort(key=lambda d: d["id"], reverse=(self.preferir == "chico"))
        return salida

    def _combinada(self, lista):
        usados = [(i, c) for i, c in lista if i in self.layout and lado_px(c) >= self.px_min]
        if len(usados) < MIN_MARCADORES:
            return None
        obj = np.concatenate([self.layout[i] for i, _ in usados]).astype(np.float64)
        img = np.concatenate([np.asarray(c, np.float64).reshape(4, 2) for _, c in usados])
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, self.K, self.dist,
                                                        flags=cv2.SOLVEPNP_IPPE)
        except cv2.error:
            return None
        mejor = None
        for k in range(n):
            R = cv2.Rodrigues(rvecs[k])[0]
            t = np.asarray(tvecs[k], float).ravel()
            if t[2] <= 0.02:
                continue
            frente = -R[2, 2]                       # normal del pad hacia la camara
            err = float(np.ravel(errs[k])[0]) if errs is not None else 0.0
            puntaje = frente - 0.02 * err
            if mejor is None or puntaje > mejor[0]:
                mejor = (puntaje, R, t, rvecs[k], tvecs[k], err, frente)
        if mejor is None or mejor[5] > ERR_MAX_PX or mejor[6] < NORMAL_MIN:
            self.n_rechazada += 1
            return None
        _, R, t, rvec, tvec, err, _ = mejor
        ids = [i for i, _ in usados]
        # tamano para el peso de la medicion: el marcador mas grande en la imagen
        lp = max(lado_px(c) for _, c in usados)
        # posicion del centro del pad en la imagen (aviso CENTRADO para el piloto)
        uv, _ = cv2.projectPoints(np.zeros((1, 3)), rvec, tvec, self.K, self.dist)
        uv = uv.reshape(2)
        W, H = 2 * self.K[0, 2], 2 * self.K[1, 2]
        if not (-0.5 * W <= uv[0] <= 1.5 * W and -0.5 * H <= uv[1] <= 1.5 * H):
            p = self.K @ (t / t[2])                 # fuera del campo: sin distorsion
            uv = p[:2]
        self.n_combinada += 1
        idm = 1 if 1 in ids else (2 if 2 in ids else min(ids))
        return dict(id=idm, lado_px=lp, esquinas=uv.reshape(1, 2).astype(np.float32),
                    rvec=rvec, tvec=tvec, punto_cv=t.copy(), ids_usados=ids, err_px=err)

    def _escalar_id2(self, comb, simples):
        """Aprende la razon de escala del ID 2 con una referencia y la aplica si solo hay ID 2."""
        d2 = next((d for d in simples if d["id"] == 2), None)
        if d2 is None:
            return simples
        ref = comb if comb is not None else next((d for d in simples if d["id"] == 1), None)
        z2 = float(d2["punto_cv"][2])
        if ref is not None:
            zr = float(np.ravel(ref["punto_cv"])[2])
            if z2 > 0.02 and zr > 0.02:
                r = min(max(zr / z2, 1.0 - ESCALA_MAX), 1.0 + ESCALA_MAX)
                self.escala_id2 += ALFA_ESCALA * (r - self.escala_id2)
                self.n_escala += 1
            return simples
        if self.n_escala < 5 or comb is not None or simples[0] is not d2:
            return simples
        k = self.escala_id2
        d2 = dict(d2, tvec=np.asarray(d2["tvec"], float) * k,
                  punto_cv=np.asarray(d2["punto_cv"], float) * k, escala=k)
        self.n_id2_corregida += 1
        return [d2] + [d for d in simples if d["id"] != 2]

    def detectar(self, gris):
        lista = self._lista_cruda(gris)
        simples = self._simples(lista)
        comb = self._combinada(lista)
        simples = self._escalar_id2(comb, simples)
        return simples if comb is None else [comb] + simples
