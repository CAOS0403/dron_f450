"""
Vision del pad ArUco anidado (modulo compartido por ver_camara.py y
aterrizaje_pd_ff.py).

Pad: DICT_4X4_50
  ID 1 (grande, lado L)  -> centro = punto de aterrizaje.
  ID 2 (chico,  lado S)  -> dentro de la celda (fila 2, col 2) del ID 1, es
                            decir a (-L/12, +L/12) del centro, en el marco del
                            marcador (x derecha, y arriba del dibujo, z hacia
                            fuera del papel).
De lejos solo se lee el ID 1; de cerca solo el ID 2. Con cualquiera de los dos
se obtiene la posicion del MISMO punto (centro del ID 1) en el marco de la
camara.

Marcos:
  camara (OpenCV): x a la derecha de la imagen, y hacia abajo, z al frente.
  dron FRD:        adelante = -y_cv, derecha = +x_cv, abajo = +z_cv
                   (la parte de arriba de la imagen es la nariz del dron).
"""
import json
import math
import os

import cv2
import numpy as np

# Camara simulada (models/iris_downcam): la OV9281 del F450, 1280 x 800, HFOV 1.0340 rad
# (fx = 1125.7 px, como la calibracion real), sin distorsion. Antes: 640 x 480, HFOV 1.20
ANCHO, ALTO, HFOV = 1280, 800, 1.0340
FX = (ANCHO / 2.0) / math.tan(HFOV / 2.0)
K = np.array([[FX, 0, ANCHO / 2.0], [0, FX, ALTO / 2.0], [0, 0, 1]], float)
DIST = np.zeros(5)


# --- Camara del F450 en la simulacion (modelo models/f450_downcam, --modelo f450) ---
# Gazebo dibuja una imagen ideal (sin distorsion) mas ancha que la real, y CamaraReal la
# convierte en la imagen que daria la OV9281 con su calibracion (real/calib.json: fuerte
# distorsion de barril, k1 = -0.463, y centro optico a 41 px del centro). Asi la vision corre
# con la calibracion real, igual que en el dron. La camara real ve 68.3 x 41.3 grados (la
# ideal anterior, 59.2 x 39.1) y ve mas hacia arriba de la imagen que hacia abajo
# (0.42 contra 0.33 de la altura).
FUENTE_F450 = (1440, 990, 900.0)        # ancho, alto [px] y focal [px] de la imagen de Gazebo
HFOV_FUENTE_F450 = 2.0 * math.atan(FUENTE_F450[0] / 2.0 / FUENTE_F450[2])    # 1.3495 rad
CALIB_F450 = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "real", "calib.json")


def cargar_calib_f450(ruta=CALIB_F450):
    """-> (K, dist, (ancho, alto)) de la calibracion de la camara real."""
    with open(ruta) as f:
        c = json.load(f)
    return (np.array(c["K"], float), np.array(c["dist"], float).ravel(),
            (int(c["width"]), int(c["height"])))


class CamaraReal:
    """Imagen ideal de Gazebo (FUENTE_F450) -> imagen de la camara real (K, dist)."""

    def __init__(self, K_real=None, dist=None, tam=None, fuente=FUENTE_F450):
        if K_real is None:
            K_real, dist, tam = cargar_calib_f450()
        self.K, self.dist, self.tam = np.asarray(K_real, float), np.asarray(dist, float).ravel(), tam
        self.fuente = fuente
        ws, hs, fs = fuente
        w, h = tam
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        # pixel real -> rayo (x, y): se invierte el modelo de distorsion de OpenCV por punto
        # fijo (lo mismo que cv2.undistortPoints, con mas iteraciones para las esquinas)
        k1, k2, p1, p2, k3 = (list(self.dist) + [0.0] * 5)[:5]
        xd = (u - self.K[0, 2]) / self.K[0, 0]
        yd = (v - self.K[1, 2]) / self.K[1, 1]
        x, y = xd.copy(), yd.copy()
        for _ in range(60):
            r2 = x * x + y * y
            rad = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
            dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
            dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
            x, y = (xd - dx) / rad, (yd - dy) / rad
        mx = (fs * x + (ws - 1) / 2.0).astype(np.float32)
        my = (fs * y + (hs - 1) / 2.0).astype(np.float32)
        self.cubre = bool(mx.min() >= 0 and my.min() >= 0 and mx.max() <= ws - 1 and my.max() <= hs - 1)
        self.m1, self.m2 = cv2.convertMaps(mx, my, cv2.CV_16SC2)

    def aplicar(self, img):
        ws, hs, _ = self.fuente
        if img.shape[1] != ws or img.shape[0] != hs:
            raise ValueError(
                f"La imagen es de {img.shape[1]} x {img.shape[0]} y la camara del modelo F450 da "
                f"{ws} x {hs}. Con el mundo plataforma_oscilatoria.sdf (Iris) no se usa --modelo f450; "
                "con plataforma_f450.sdf si.")
        return cv2.remap(img, self.m1, self.m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                         borderValue=0)


# camara (OpenCV) -> cuerpo FRD
R_FRD_CV = np.array([[0.0, -1.0, 0.0],
                     [1.0, 0.0, 0.0],
                     [0.0, 0.0, 1.0]])

CELDA_RC = (2, 2)   # celda del ID 1 donde esta el ID 2 (ver tools/generar_pad.py)


def offset_chico(lado_grande):
    """Centro del ID 2 respecto al centro del ID 1 en el marco del marcador [m]."""
    r, c = CELDA_RC
    celda = lado_grande / 6.0
    return np.array([(c + 0.5) * celda - lado_grande / 2.0,
                     lado_grande / 2.0 - (r + 0.5) * celda, 0.0])


def tabla_marcadores(lado_grande=0.18, lado_chico=0.02, centro_chico=None):
    """id -> (lado [m], vector del centro del marcador al punto de aterrizaje,
    expresado en el marco del marcador).

    centro_chico: posicion del centro del ID 2 respecto al centro del ID 1, en el
    marco del ID 1 (x a la derecha del dibujo, y hacia arriba del dibujo) [m].
    None = pad anidado (ID 2 dentro de la celda (2, 2) del ID 1). Para un ID 2
    impreso aparte (p. ej. el de 5 cm del dron real) hay que medirlo; el ID 2 debe
    estar impreso con la misma orientacion que el ID 1."""
    c = offset_chico(lado_grande) if centro_chico is None else \
        np.array([centro_chico[0], centro_chico[1], 0.0], float)
    return {
        1: (lado_grande, np.zeros(3)),
        2: (lado_chico, -c),
    }


# Correccion de errores del decodificador ArUco. DICT_4X4_50 admite 1 bit
# (maxCorrectionBits = 1), pero con el valor por defecto de OpenCV (0.6) se usan
# int(0.6 * 1) = 0 bits. Con 1.0 se corrige 1 bit (la celda del ID 1 que tapa el
# ID 2 cuando se ve como una mancha oscura). Solo se aceptan los ID 1 y 2.
CORRECCION = 1.0

# El ID 2 anidado rompe la lectura del ID 1 cuando la camara lo resuelve: OpenCV
# rechaza el ID 1 aunque la imagen sea perfecta. Con 640x480 pasaba por debajo de
# ~0.9 m; con la OV9281 a 1280x800, por debajo de ~1.6 m, y el control quedaba con
# el ID 2 de 12-15 px, con 10-20 cm de error de profundidad en Gazebo (etapa A, 3
# nov). Si el ID 1 no aparece, se busca otra vez en la imagen reducida (el ID 2 se
# vuelve una mancha) y sus esquinas se refinan en la imagen completa.
REDUCCIONES = (2, 4, 8)
PX_MIN = 20.0      # marcadores mas chicos en la imagen no se usan (ID 2 a mas de ~1.1 m)


def crear_detector():
    if not hasattr(cv2, "aruco"):
        raise SystemExit("Esta instalacion de OpenCV no trae el modulo aruco.\n"
                         "Instala: python3 -m pip install --user 'opencv-contrib-python<4.11'")
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, "ArucoDetector"):            # OpenCV >= 4.7
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.errorCorrectionRate = CORRECCION
        det = cv2.aruco.ArucoDetector(d, p)
        return lambda g: det.detectMarkers(g)
    p = cv2.aruco.DetectorParameters_create()          # OpenCV 4.5 (Ubuntu 22.04)
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.errorCorrectionRate = CORRECCION
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)


class DetectorPad:
    """Detecta el pad y devuelve el punto de aterrizaje en el marco de la camara."""

    def __init__(self, lado_grande=0.18, lado_chico=0.02, K_=K, dist=DIST, centro_chico=None,
                 preferir="grande", px_min=PX_MIN):
        """K_, dist: calibracion de la camara (por defecto, la camara ideal de Gazebo).
        preferir: si se ven los dos, cual usar primero ('grande' = ID 1, 'chico' = ID 2).
        px_min: lado minimo en la imagen para usar un marcador [px]."""
        self.tabla = tabla_marcadores(lado_grande, lado_chico, centro_chico)
        self.K = np.asarray(K_, float)
        self.dist = np.asarray(dist, float).ravel()
        self.preferir = preferir
        self.px_min = px_min
        self._det = crear_detector()
        self.n_reducida = 0          # veces que el ID 1 salio de la imagen reducida

    def _buscar_id1_reducido(self, gris):
        """Esquinas (4x2) del ID 1 buscado en la imagen reducida, o None."""
        h, w = gris.shape[:2]
        for f in REDUCCIONES:
            chica = cv2.resize(gris, (w // f, h // f), interpolation=cv2.INTER_AREA)
            esq, ids, _ = self._det(chica)
            if ids is None:
                continue
            for k, idm in enumerate(ids.ravel().tolist()):
                if idm != 1:
                    continue
                c = (esq[k].reshape(4, 2).astype(np.float32) + 0.5) * f - 0.5
                c = c.reshape(-1, 1, 2)
                cv2.cornerSubPix(gris, c, (2 * f + 1, 2 * f + 1), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
                self.n_reducida += 1
                return c.reshape(4, 2)
        return None

    def detectar(self, gris):
        """Lista de detecciones validas del pad, ordenadas por preferencia
        (primero el ID 1). Cada una es un dict con:
          id, lado_px, esquinas (4x2), rvec, tvec,
          punto_cv: punto de aterrizaje en el marco de la camara [m]."""
        esquinas, ids, _ = self._det(gris)
        lista = [] if ids is None else \
            [(idm, esquinas[k].reshape(4, 2).astype(np.float32))
             for k, idm in enumerate(ids.ravel().tolist())]
        if 1 in self.tabla and all(idm != 1 for idm, _ in lista):
            c1 = self._buscar_id1_reducido(gris)
            if c1 is not None:
                lista.append((1, c1))
        salida = []
        for idm, c in lista:
            if idm not in self.tabla:
                continue
            lado, off = self.tabla[idm]
            s = lado / 2.0
            obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
            ok, rvec, tvec = cv2.solvePnP(obj, c, self.K, self.dist,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            R, _ = cv2.Rodrigues(rvec)
            t = tvec.ravel()
            if t[2] <= 0.02:
                continue
            lado_px = float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)))
            if lado_px < self.px_min:
                continue
            salida.append(dict(id=idm, lado_px=lado_px, esquinas=c, rvec=rvec, tvec=tvec,
                               punto_cv=R @ off + t))
        salida.sort(key=lambda d: d["id"], reverse=(self.preferir == "chico"))
        return salida


def cv_a_frd(v):
    return R_FRD_CV @ np.asarray(v, float)
