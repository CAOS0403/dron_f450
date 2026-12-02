#!/usr/bin/env python3
"""
Muestra la camara hacia abajo del Iris y detecta el pad ArUco anidado.

- Suscribe a /downcam/image (Gazebo) y detecta DICT_4X4_50:
    ID 1 (grande, 0.18 m) de lejos, ID 2 (chico, 0.02 m) de cerca.
- Con cualquiera de los dos calcula el MISMO punto: el centro del ID 1
  (punto de aterrizaje), y lo imprime en el marco del dron (FRD):
    adelante [m], derecha [m], abajo [m]
- Tambien imprime la tasa de deteccion (Hz) y que ID se esta usando.

Uso:
  python3 ver_camara.py                       # ventana + consola
  python3 ver_camara.py --sin-ventana         # solo consola
  python3 ver_camara.py --lado-grande 0.18 --lado-chico 0.02
Salir: tecla q en la ventana o Ctrl+C.
"""
import argparse
import os
import sys
import threading
import time

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_pad import DIST, FX, K, DetectorPad, cv_a_frd  # noqa: E402


def imagen_gz(m):
    buf = np.frombuffer(m.data, np.uint8)
    paso = m.step if m.step else m.width * 3
    return buf.reshape(m.height, paso)[:, :m.width * 3].reshape(m.height, m.width, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/downcam/image")
    ap.add_argument("--lado-grande", type=float, default=0.18, help="lado del ID 1 [m]")
    ap.add_argument("--lado-chico", type=float, default=0.02, help="lado del ID 2 [m]")
    ap.add_argument("--sin-ventana", action="store_true")
    ap.add_argument("--modelo", choices=("iris", "f450"), default="iris",
                    help="f450: mundo plataforma_f450.sdf (camara real con distorsion, montada "
                         "con lo de arriba de la imagen hacia la cola)")
    args = ap.parse_args()

    camara = None
    if args.modelo == "f450":
        from vision_pad import CamaraReal
        camara = CamaraReal()
        pad = DetectorPad(args.lado_grande, args.lado_chico, K_=camara.K, dist=camara.dist)
    else:
        pad = DetectorPad(args.lado_grande, args.lado_chico)
    ultimo = {"img": None, "n": 0}
    lock = threading.Lock()

    def on_image(m: Image):
        if m.width == 0 or m.height == 0:
            return
        img = imagen_gz(m)
        if camara is not None:
            img = camara.aplicar(img)
        with lock:
            ultimo["img"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ultimo["n"] += 1

    node = Node()
    if not node.subscribe(Image, args.topic, on_image):
        raise SystemExit(f"No se pudo suscribir a {args.topic}")
    print(f"Escuchando {args.topic} ... (fx = {FX:.1f} px)")

    n_proc = 0
    n_id = {1: 0, 2: 0}
    t_rep = time.time()
    visto = -1
    try:
        while True:
            with lock:
                img, n = ultimo["img"], ultimo["n"]
            if img is None or n == visto:
                if not args.sin_ventana:
                    cv2.waitKey(5)
                else:
                    time.sleep(0.005)
                continue
            visto = n
            img = img.copy()
            n_proc += 1
            dets = pad.detectar(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
            texto = "Pad: no detectado"
            for d in dets:
                cv2.aruco.drawDetectedMarkers(img, [d["esquinas"].reshape(1, 4, 2)],
                                              np.array([[d["id"]]]))
            if dets:
                d = dets[0]
                n_id[d["id"]] += 1
                f, r, dn = cv_a_frd(d["punto_cv"])
                if camara is not None:      # F450: arriba de la imagen = cola
                    f, r = -f, -r
                texto = f"ID {d['id']}  adelante {f:+.3f}  derecha {r:+.3f}  abajo {dn:.3f} m"
                cv2.drawFrameAxes(img, K, DIST, d["rvec"], d["tvec"],
                                  0.09 if d["id"] == 1 else 0.015)
                u, v, w = K @ d["punto_cv"]
                cv2.drawMarker(img, (int(u / w), int(v / w)), (0, 255, 0),
                               cv2.MARKER_CROSS, 18, 2)
            cv2.putText(img, texto, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 0, 255), 2)
            ahora = time.time()
            if ahora - t_rep >= 1.0:
                dt = ahora - t_rep
                print(f"{texto:62s} | imagenes {n_proc / dt:5.1f} Hz, "
                      f"ID1 {n_id[1] / dt:5.1f} Hz, ID2 {n_id[2] / dt:5.1f} Hz (reloj PC)")
                n_proc = 0
                n_id = {1: 0, 2: 0}
                t_rep = ahora
            if not args.sin_ventana:
                cv2.imshow("Camara hacia abajo (q para salir)", img)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
