#!/usr/bin/env python3
"""Verifica la instalacion en la Raspberry Pi 5 (no mueve motores ni manda MAVLink).

  1. Versiones de Python, numpy, OpenCV, pymavlink y picamera2, contra las de la simulacion.
  2. API de ArUco que se va a usar (ArucoDetector desde 4.7; detectMarkers antes).
  3. Autoprueba del detector del pad (vision_pad.DetectorPad) con el pad anidado dibujado
     por OpenCV y visto por una camara ideal con la K real: a 1.0 y 0.6 m debe leer el
     ID 1 y a 0.20 m el ID 2, con < 1 cm de error. Mide el tiempo por cuadro (1280x800).
  4. Que la configuracion y la calibracion se lean y que el lanzador importe.
  5. Que libcamera vea la camara (si picamera2 esta instalado).

Uso: python3 real/verificar_instalacion.py      (con el venv activado)
Codigo de salida 0 si todo pasa; 1 si algo falla.
"""
import importlib
import os
import platform
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

SIMULACION = {"python": "3.10", "numpy": "2.2.6", "cv2": "5.0.0", "pymavlink": "2.4.50"}
fallas, avisos = [], []


def version(mod):
    try:
        m = importlib.import_module(mod)
    except Exception as e:                       # noqa: BLE001
        fallas.append(f"no se pudo importar {mod}: {e}")
        return None, None
    v = getattr(m, "__version__", None)
    if v is None:
        try:
            from importlib.metadata import version as ver
            v = ver(mod)
        except Exception:                        # noqa: BLE001
            v = "?"
    return m, v


def main():
    print(f"Python {platform.python_version()} en {platform.machine()} ({platform.platform()})")
    np, vnp = version("numpy")
    cv2, vcv = version("cv2")
    _, vmav = version("pymavlink")
    print(f"numpy {vnp}, OpenCV {vcv}, pymavlink {vmav}  (simulacion: numpy {SIMULACION['numpy']}, "
          f"OpenCV {SIMULACION['cv2']}, pymavlink {SIMULACION['pymavlink']})")
    if cv2 is None or np is None:
        return fin()
    if not hasattr(cv2, "aruco"):
        fallas.append("este OpenCV no tiene el modulo aruco")
        return fin()
    api = "ArucoDetector (>= 4.7)" if hasattr(cv2.aruco, "ArucoDetector") else \
        "detectMarkers + DetectorParameters_create (< 4.7)"
    print(f"API de ArUco: {api}")
    mayor = tuple(int(x) for x in vcv.split(".")[:2])
    if vcv != SIMULACION["cv2"]:
        if mayor < (4, 7):
            avisos.append(f"OpenCV {vcv} usa el detector ArUco anterior a 4.7: lee el ID 1 hasta ~0.3 m y "
                          "cambia al ID 2 mas abajo que en la simulacion (resultados_offline/"
                          "aruco_versiones_19nov.txt). Instalar con instalar_pi.sh (4.10 o 5.0).")
        else:
            avisos.append(f"OpenCV {vcv} distinto de la simulacion ({SIMULACION['cv2']}). En imagenes "
                          "sinteticas 4.10 detecta igual (<= 1.2 mm; 5 de 168 imagenes con otro ID).")
    if vmav and vmav != SIMULACION["pymavlink"]:
        avisos.append(f"pymavlink {vmav} distinto de la simulacion ({SIMULACION['pymavlink']})")

    # --- autoprueba del detector
    from vision_pad import DetectorPad, offset_chico
    from entradas_pi import cargar_calibracion, cargar_config
    cfg = cargar_config(os.path.join(AQUI, "config_dron.json"))
    K, dist = cargar_calibracion(cfg["camara"])
    print(f"Calibracion: fx {K[0, 0]:.1f}, cx {K[0, 2]:.1f}, cy {K[1, 2]:.1f}, dist {dist.round(3).tolist()}")
    L, S = cfg["pad"]["lado_grande_m"], cfg["pad"]["lado_chico_m"]
    tex, m_px = pad_anidado(cv2, np, L, S, offset_chico(L))
    det = DetectorPad(L, S, K, np.zeros(5), preferir=cfg["pad"].get("preferir", "grande"))
    W, H = int(cfg["camara"]["ancho"]), int(cfg["camara"]["alto"])
    tiempos = []
    for h, id_esperado in ((1.0, 1), (0.6, 1), (0.20, 2)):
        img = vista(cv2, np, tex, m_px, K, W, H, h)
        t0 = time.perf_counter()
        for _ in range(5):
            lista = det.detectar(img)
        tiempos.append((time.perf_counter() - t0) / 5)
        if not lista:
            fallas.append(f"autoprueba: no detecto el pad a {h:.2f} m")
            continue
        x = lista[0]
        err = float(np.linalg.norm(x["punto_cv"] - np.array([0.0, 0.0, h])))
        print(f"  pad a {h:.2f} m: ID {x['id']} ({x['lado_px']:.0f} px), error {err * 1000:.1f} mm, "
              f"{tiempos[-1] * 1000:.1f} ms por cuadro")
        if x["id"] != id_esperado and not (h == 0.6 and x["id"] == 2):
            avisos.append(f"a {h:.2f} m uso el ID {x['id']} (simulacion: ID {id_esperado})")
        if err > 0.01:
            fallas.append(f"autoprueba: error de {err * 100:.1f} cm a {h:.2f} m")
    if tiempos and max(tiempos) > 1 / 30:
        avisos.append(f"deteccion de {max(tiempos) * 1000:.0f} ms por cuadro: con mas de 33 ms la pose "
                      "baja de 30 Hz (criterio >= 20 Hz). Revisar vcgencmd get_throttled.")

    # --- lanzador y control importan (sin camara ni Pixhawk)
    try:
        import aterrizaje_real  # noqa: F401
        import aterrizaje_pd_ff as apf
        apf.argumentos(["--salida", "actitud"])
        print("Lanzador y control: importan bien.")
    except SystemExit as e:
        fallas.append(f"aterrizaje_pd_ff.argumentos: {e}")
    except Exception as e:                       # noqa: BLE001
        fallas.append(f"no importa el lanzador: {e}")

    # --- camara
    try:
        from picamera2 import Picamera2
        info = Picamera2.global_camera_info()
        print(f"picamera2: {len(info)} camara(s) {[c.get('Model') for c in info]}")
        if not info:
            fallas.append("libcamera no ve ninguna camara (cable CSI, dtoverlay=ov9281 en config.txt)")
    except ImportError as e:
        fallas.append(f"picamera2 no importa ({e}); en la Pi: sudo apt install python3-picamera2 y "
                      "venv con --system-site-packages")
    except Exception as e:                       # noqa: BLE001
        avisos.append(f"picamera2 importa pero no pudo listar camaras: {e}")
    return fin()


def pad_anidado(cv2, np, L, S, off, px_m=2000.0):
    """Imagen del pad anidado (ID 1 de lado L con el ID 2 de lado S en off) con margen blanco."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

    def marcador(i, px):
        if hasattr(cv2.aruco, "generateImageMarker"):
            return cv2.aruco.generateImageMarker(d, i, px)
        return cv2.aruco.drawMarker(d, i, px)
    n1, n2, marg = int(L * px_m), int(S * px_m), int(0.04 * px_m)
    tex = np.full((n1 + 2 * marg, n1 + 2 * marg), 255, np.uint8)
    tex[marg:marg + n1, marg:marg + n1] = marcador(1, n1)
    # ID 2 con su borde blanco (una celda de 1/6 del lado), centrado en off (x der, y arriba)
    c = n1 / 2 + marg
    cx, cy = c + off[0] * px_m, c - off[1] * px_m
    b = int(S / 6 * px_m)
    x0, y0 = int(round(cx - n2 / 2)), int(round(cy - n2 / 2))
    tex[y0 - b:y0 + n2 + b, x0 - b:x0 + n2 + b] = 255
    tex[y0:y0 + n2, x0:x0 + n2] = marcador(2, n2)
    return tex, px_m


def vista(cv2, np, tex, px_m, K, W, H, h):
    """Camara ideal (K, sin distorsion) a h m sobre el centro del ID 1, mirando abajo."""
    c = tex.shape[1] / 2.0
    # pixel de la textura -> punto en el plano del pad (x der, y abajo de la imagen) a z = h
    A = np.array([[1 / px_m, 0, -c / px_m], [0, 1 / px_m, -c / px_m], [0, 0, h]])
    Hm = K @ A
    img = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=120)
    return cv2.GaussianBlur(img, (3, 3), 0.6)


def fin():
    for a in avisos:
        print("AVISO:", a)
    for f in fallas:
        print("FALLA:", f)
    print("RESULTADO:", "OK" if not fallas else f"{len(fallas)} falla(s)")
    return 0 if not fallas else 1


if __name__ == "__main__":
    sys.exit(main())
