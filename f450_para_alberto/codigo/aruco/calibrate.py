#!/usr/bin/env python3
"""Calibra la camara con un tablero de ajedrez.

1. Corre:  python3 calibrate.py --square-mm 25
2. Abre http://192.168.137.242:8000. Primero gira el lente hasta que "Enfoque"
   este lo mas alto posible con el tablero a la distancia de trabajo.
3. Pon el tablero en una posicion y dejalo QUIETO ~1 s hasta que capture
   (la pantalla parpadea). Cambia de posicion: cerca, lejos, en las cuatro
   esquinas de la imagen e inclinado en varios angulos.
4. Al llegar a --shots calcula la calibracion, descarta las fotos malas y la
   guarda en calib.npz. Las fotos quedan en calib_imgs/ para revisarlas.

Recalcular con las fotos ya guardadas, sin la camara:
    python3 calibrate.py --square-mm 25 --from-images
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--camera", type=int, default=0)
parser.add_argument("--cols", type=int, default=9, help="esquinas internas a lo ancho")
parser.add_argument("--rows", type=int, default=6, help="esquinas internas a lo alto")
parser.add_argument("--square-mm", type=float, required=True, help="lado de un cuadro, medido con regla")
parser.add_argument("--shots", type=int, default=25)
parser.add_argument("--out", default="calib.npz")
parser.add_argument("--img-dir", default="calib_imgs")
parser.add_argument("--from-images", action="store_true", help="usar las fotos guardadas en --img-dir")
args = parser.parse_args()

pattern = (args.cols, args.rows)
board = np.zeros((args.cols * args.rows, 3), np.float32)
board[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * args.square_mm / 1000.0
SB_FLAGS = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY


def sharpness(gray):
    return cv2.Laplacian(gray, cv2.CV_64F).var()


def capture_views():
    from camstream import Camera, VideoServer, put_lines

    os.makedirs(args.img_dir, exist_ok=True)
    for old in glob.glob(os.path.join(args.img_dir, "*.png")):
        os.remove(old)
    cam = Camera(args.camera)
    video = VideoServer()
    views = []
    poses = []  # (centro x, centro y, tamano) de cada captura, para no repetir posiciones
    prev = None
    still_since = None

    while len(views) < args.shots:
        gray = cam.gray()
        # Deteccion rapida en la imagen completa: reducida, los cuadros de lejos quedan muy chicos.
        found, corners = cv2.findChessboardCorners(
            gray, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        sharp = sharpness(gray)
        status = "Buscando tablero..."

        if found:
            pts = corners.reshape(-1, 2)
            cv2.drawChessboardCorners(view, pattern, pts.reshape(-1, 1, 2).astype(np.float32), True)
            moving = prev is None or np.abs(pts - prev).max() > 3.0
            still_since = None if moving else (still_since or time.time())
            prev = pts
            cx, cy = pts.mean(axis=0)
            size = np.linalg.norm(pts[0] - pts[-1])
            new_pose = all(abs(cx - px) > 80 or abs(cy - py) > 80 or abs(size - ps) > 0.15 * ps
                           for px, py, ps in poses)
            if not new_pose:
                status = "Posicion repetida - mueve el tablero"
            elif still_since is None:
                status = "Quieto..."
            elif time.time() - still_since > 0.7:
                # Deteccion precisa (subpixel) sobre la imagen completa, ya con el tablero quieto.
                ok, precise = cv2.findChessboardCornersSB(gray, pattern, flags=SB_FLAGS)
                if ok:
                    cv2.imwrite(os.path.join(args.img_dir, f"{len(views):02d}.png"), gray)
                    views.append(precise)
                    poses.append((cx, cy, size))
                    print(f"Captura {len(views)}/{args.shots}", flush=True)
                    view[:] = 255 - view  # destello para que se note la captura
                still_since = None
            else:
                status = "Quieto..."
        else:
            prev, still_since = None, None

        put_lines(view, [f"Capturas: {len(views)}/{args.shots}", f"Enfoque: {sharp:.0f}", status])
        video.publish(view)
    return views, (cam.w, cam.h)


def load_views():
    files = sorted(glob.glob(os.path.join(args.img_dir, "*.png")))
    views, size = [], None
    for f in files:
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=SB_FLAGS)
        print(f"{os.path.basename(f)}: {'ok' if ok else 'no se encontro el tablero'}  enfoque={sharpness(gray):.0f}")
        if ok:
            views.append(corners)
    return views, size


def calibrate(views, size):
    """calibrateCamera con varios arranques: con una lente muy distorsionada y muchas fotos
    en los bordes, el arranque automatico de OpenCV puede caer en una solucion falsa
    (fx al doble). Tambien se calibra cada mitad de las fotos, se usa como valor inicial
    para todas y se queda el resultado de menor RMS."""
    obj = [board] * len(views)
    best = cv2.calibrateCamera(obj, views, size, None, None)
    if len(views) >= 16:
        half = len(views) // 2
        for part in (views[:half], views[half:], views[::2], views[1::2]):
            _, K0, d0, _, _ = cv2.calibrateCamera([board] * len(part), part, size, None, None)
            res = cv2.calibrateCamera(obj, views, size, K0, d0, flags=cv2.CALIB_USE_INTRINSIC_GUESS)
            if res[0] < best[0]:
                best = res
    rms, K, dist, rvecs, tvecs = best
    errors = []
    for o, v, r, t in zip(obj, views, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        errors.append(np.sqrt(np.mean(np.sum((proj - v) ** 2, axis=2))))
    return rms, K, dist, np.array(errors)


views, size = load_views() if args.from_images else capture_views()
if len(views) < 8:
    raise SystemExit(f"Solo {len(views)} fotos validas; se necesitan al menos 8.")

print("Calculando calibracion...", flush=True)
keep = np.arange(len(views))
rms, K, dist, errors = calibrate(views, size)
# Descarta las fotos que se alejan mucho del resto (borrosas o mal detectadas) y recalcula.
while len(keep) > 8 and errors.max() > max(1.0, 2.5 * np.median(errors)):
    worst = errors.argmax()
    print(f"  Descartando foto {keep[worst]:02d} (error {errors[worst]:.2f} px)")
    keep = np.delete(keep, worst)
    rms, K, dist, errors = calibrate([views[i] for i in keep], size)

np.savez(args.out, K=K, dist=dist, width=size[0], height=size[1], rms=rms)
print(f"Fotos usadas: {len(keep)}/{len(views)}")
print(f"Error RMS: {rms:.3f} px  ({'bueno' if rms < 0.5 else 'aceptable' if rms < 1.0 else 'malo, repite la calibracion'})")
print(f"fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}  (cx,cy deberian estar cerca de {size[0] // 2},{size[1] // 2})")
print(f"Guardado en {args.out}")
