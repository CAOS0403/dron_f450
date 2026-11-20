#!/usr/bin/env python3
"""
Genera el pad de aterrizaje con ArUco ANIDADO (DICT_4X4_50):

  - ID 1 (grande): lado L (por defecto 180 mm) -> se ve de lejos.
  - ID 2 (chico):  lado S (por defecto 20 mm) dentro de la celda blanca
                   (fila 2, columna 2) del ID 1 -> se ve de cerca.

Por que el chico mide 2 cm y no 5 cm
------------------------------------
El ID 1 de 18 cm tiene 6 x 6 celdas de 3 cm (incluido el borde negro). En
DICT_4X4_50 OpenCV no corrige ningun bit, asi que cualquier celda que cambie
de color hace ilegible al marcador grande. Un cuadro de 5 cm cubre al menos
2 x 2 celdas y siempre cambia varias; uno de 2 cm cabe dentro de UNA celda
blanca (con 5 mm de blanco alrededor) y solo "oscurece" esa celda.

Resultado (verificado con un barrido de 0.1 a 1.5 m, desplazamientos,
inclinacion y giro): de lejos solo se lee el ID 1, de cerca solo el ID 2, y
el cambio es limpio. El chico queda a (-L/12, +L/12) del centro del grande,
en el marco del marcador (x a la derecha, y hacia arriba del dibujo).

Salidas (en la carpeta del modelo de Gazebo):
  materials/textures/pad_anidado.png  textura del plano (lado = L + 2*margen)

Opcional (--pdf ruta.pdf, requiere Pillow): hoja carta a escala 1:1 para
imprimir.

Uso:
  python3 generar_pad.py                       # 180 mm + 20 mm
  python3 generar_pad.py --grande 186 --chico 20
"""
import argparse
import os

import cv2
import numpy as np

DIC = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
CELDA_RC = (2, 2)      # celda blanca del ID 1 donde va el ID 2 (fila, columna)


def marcador(idm, px):
    if hasattr(cv2.aruco, "generateImageMarker"):      # OpenCV >= 4.7
        return cv2.aruco.generateImageMarker(DIC, idm, px)
    return cv2.aruco.drawMarker(DIC, idm, px)          # OpenCV 4.5


def pad(L_mm, S_mm, margen_mm, px_mm):
    """Imagen en escala de grises del pad completo (L + 2*margen)."""
    lado = L_mm + 2 * margen_mm
    n = int(round(lado * px_mm))
    img = np.full((n, n), 255, np.uint8)
    o = int(round(margen_mm * px_mm))
    Lp = int(round(L_mm * px_mm))
    img[o:o + Lp, o:o + Lp] = marcador(1, Lp)
    # comprobar que la celda elegida es blanca en el ID 1
    bits = (marcador(1, 6 * 10)[5::10, 5::10] > 127)
    r, c = CELDA_RC
    if not bits[r, c]:
        raise SystemExit("La celda elegida no es blanca en el ID 1")
    celda = Lp / 6.0
    cx = o + (c + 0.5) * celda
    cy = o + (r + 0.5) * celda
    Sp = int(round(S_mm * px_mm))
    x0 = int(round(cx - Sp / 2.0))
    y0 = int(round(cy - Sp / 2.0))
    img[y0:y0 + Sp, x0:x0 + Sp] = marcador(2, Sp)
    return img


def offset_chico(L_m):
    """Centro del ID 2 respecto al centro del ID 1, en el marco del marcador
    (x derecha, y arriba del dibujo), en metros."""
    r, c = CELDA_RC
    celda = L_m / 6.0
    return ((c + 0.5) * celda - L_m / 2.0, L_m / 2.0 - (r + 0.5) * celda)


def hacer_pdf(ruta, L_mm, S_mm):
    from PIL import Image, ImageDraw, ImageFont
    dpi = 600
    mm = dpi / 25.4
    W, H = int(215.9 * mm), int(279.4 * mm)                 # carta
    hoja = Image.new("L", (W, H), 255)
    margen = 10.0                                           # blanco alrededor
    p = pad(L_mm, S_mm, margen, mm)
    lado = p.shape[0]
    x0 = (W - lado) // 2
    y0 = int(25 * mm)
    hoja.paste(Image.fromarray(p), (x0, y0))
    d = ImageDraw.Draw(hoja)
    g = 150
    t = int(4 * mm)
    for (x, y, sx, sy) in [(x0, y0, -1, -1), (x0 + lado, y0, 1, -1),
                           (x0, y0 + lado, -1, 1), (x0 + lado, y0 + lado, 1, 1)]:
        d.line([(x + sx * 1 * mm, y), (x + sx * (1 * mm + t), y)], fill=g, width=4)
        d.line([(x, y + sy * 1 * mm), (x, y + sy * (1 * mm + t))], fill=g, width=4)
    try:
        f = ImageFont.truetype("DejaVuSans.ttf", int(4.2 * mm))
        fs = ImageFont.truetype("DejaVuSans.ttf", int(3.2 * mm))
    except OSError:
        f = fs = ImageFont.load_default()
    d.text((x0, int(10 * mm)), f"Pad ArUco anidado DICT_4X4_50 - ID 1: {L_mm:g} mm, ID 2: {S_mm:g} mm",
           fill=0, font=f)
    yr = y0 + lado + int(14 * mm)
    xr = x0
    d.line([(xr, yr), (xr + 100 * mm, yr)], fill=0, width=6)
    for k in range(11):
        hh = 3 * mm if k % 5 else 5 * mm
        d.line([(xr + k * 10 * mm, yr), (xr + k * 10 * mm, yr - hh)], fill=0, width=5)
    d.text((xr + 103 * mm, yr - 4 * mm), "100 mm", fill=0, font=fs)
    lineas = [
        "Imprimir a ESCALA REAL (100 %, sin 'ajustar a la pagina'). Medir la regla: debe dar 100 mm.",
        "Medir el borde negro exterior del ID 1 y el del ID 2 y usar esas medidas en los scripts",
        "(--lado-grande / --lado-chico, en metros). Pegar sobre superficie blanca, plana y mate.",
        "Las esquinas grises marcan el corte con 1 cm de margen blanco.",
    ]
    for i, s in enumerate(lineas):
        d.text((x0, yr + int((6 + 5 * i) * mm)), s, fill=0, font=fs)
    hoja.save(ruta, "PDF", resolution=dpi)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--grande", type=float, default=180.0, help="lado del ID 1 [mm]")
    ap.add_argument("--chico", type=float, default=20.0, help="lado del ID 2 [mm]")
    ap.add_argument("--margen", type=float, default=60.0,
                    help="margen blanco de la textura de Gazebo [mm]")
    ap.add_argument("--px-mm", type=float, default=6.0, help="resolucion de la textura")
    ap.add_argument("--pdf", default="", help="ruta del PDF imprimible (opcional)")
    a = ap.parse_args()
    if a.chico > a.grande / 6.0 - 4.0:
        ap.error(f"el ID 2 debe medir como maximo {a.grande / 6 - 4:.1f} mm "
                 "(una celda del ID 1 menos 2 mm de blanco por lado)")

    raiz = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    tex = os.path.join(raiz, "models", "oscillating_platform", "materials", "textures",
                       "pad_anidado.png")
    img = pad(a.grande, a.chico, a.margen, a.px_mm)
    # RGB de 3 canales: algunos materiales de Ogre 1 tratan mal las texturas de 1 canal
    cv2.imwrite(tex, cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    lado_tex = (a.grande + 2 * a.margen) / 1000.0
    ox, oy = offset_chico(a.grande / 1000.0)
    print(f"Textura: {tex} ({img.shape[1]} px, plano de {lado_tex:.3f} m)")
    print(f"ID 2 respecto al centro del ID 1 (marco del marcador): x {ox:+.4f} m, y {oy:+.4f} m")
    print(f"Si cambiaste tamanos: en model.sdf pon el plano del ArUco de {lado_tex:.3f} x {lado_tex:.3f}")
    if a.pdf:
        hacer_pdf(a.pdf, a.grande, a.chico)
        print(f"PDF imprimible: {a.pdf}")


if __name__ == "__main__":
    main()
