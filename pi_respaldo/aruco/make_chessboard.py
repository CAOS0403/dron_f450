#!/usr/bin/env python3
"""Genera un tablero de ajedrez para calibrar, en PDF tamano carta a escala real.

Imprimelo al 100% ("tamano real", sin "ajustar a pagina") y mide un cuadro con regla.
"""
import argparse

from PIL import Image, ImageDraw

parser = argparse.ArgumentParser()
parser.add_argument("--cols", type=int, default=9, help="esquinas internas a lo ancho")
parser.add_argument("--rows", type=int, default=6, help="esquinas internas a lo alto")
parser.add_argument("--square-mm", type=float, default=25.0)
parser.add_argument("--out", default="tablero_9x6_25mm.pdf")
args = parser.parse_args()

DPI = 300
page_w, page_h = int(11 * DPI), int(8.5 * DPI)  # carta horizontal
sq = round(args.square_mm / 25.4 * DPI)
nx, ny = args.cols + 1, args.rows + 1
x0, y0 = (page_w - nx * sq) // 2, (page_h - ny * sq) // 2

img = Image.new("L", (page_w, page_h), 255)
draw = ImageDraw.Draw(img)
for r in range(ny):
    for c in range(nx):
        if (r + c) % 2 == 0:
            draw.rectangle([x0 + c * sq, y0 + r * sq, x0 + (c + 1) * sq - 1, y0 + (r + 1) * sq - 1], fill=0)
draw.text((x0, y0 + ny * sq + 20),
          f"{args.cols}x{args.rows} esquinas internas, cuadro = {sq / DPI * 25.4:.2f} mm. Imprimir al 100%.", fill=0)
img.save(args.out, resolution=DPI)
print(f"Guardado {args.out}")
