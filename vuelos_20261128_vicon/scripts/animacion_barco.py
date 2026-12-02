"""Animación: la plataforma como un barco con oleaje y el dron aterrizando en él.
Usa los datos Vicon reales de un vuelo (posición del dron relativa a la plataforma,
altura real de la plataforma = oleaje y orientación real del dron).
Uso: python3 -I animacion_barco.py <archivo.npz> <t_ini> <t_fin> <salida_sin_ext> [titulo]"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Ellipse, Rectangle, Circle, FancyBboxPatch
from matplotlib.transforms import Affine2D
import cv2
from PIL import Image
from comun import cargar, rpy

f, T0, T1, salida = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
titulo = sys.argv[5] if len(sys.argv) > 5 else 'Aterrizaje sobre plataforma con oleaje'
FPS, W, H = 30, 1280, 720
H_PATAS = 0.19          # marcador del dron sobre la punta de las patas
LENTO_SEG = 2.5         # últimos segundos antes del contacto en cámara lenta 0.5x

v = cargar(f, gap_dron=2.0, gap_base=3.0)
t, D, B = v['t'], v['dron'], v['base']
m = (t >= T0 - 1) & (t <= T1 + 1)
t, D, B = t[m], D[m], B[m]

def serie(x):
    ok = ~np.isnan(x)
    return lambda tt: np.interp(tt, t[ok], x[ok])

ex, ey = serie(D[:, 0] - B[:, 0]), serie(D[:, 1] - B[:, 1])
zd, zb = serie(D[:, 2]), serie(B[:, 2])
bx, by = serie(B[:, 0]), serie(B[:, 1])
roll, pitch, _ = rpy(D[:, 3:7])
pit, rol = serie(pitch), serie(roll)
zb_med = np.nanmean(B[:, 2])

# instante de contacto: altura relativa <= patas
tt = np.arange(T0, T1, 0.01)
h = zd(tt) - zb(tt)
k = np.where(h <= H_PATAS + 0.005)[0]
t_cont = tt[k[0]] if len(k) else T1
e_cont = np.hypot(ex(t_cont), ey(t_cont))
print(f'contacto en t={t_cont:.2f} s, error horizontal {e_cont*100:.1f} cm')

# línea de tiempo de cuadros: tiempo real y luego cámara lenta antes del contacto
tiempos = []
tc = T0
while tc < T1:
    tiempos.append(tc)
    lento = (t_cont - LENTO_SEG) <= tc <= t_cont + 0.6
    tc += (0.5 if lento else 1.0) / FPS
tiempos = np.array(tiempos)
N_INTRO, N_FINAL = int(1.8 * FPS), int(3.0 * FPS)

# --- escena -------------------------------------------------------------
fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(-1.75, 1.75); ax.set_ylim(-0.22, 1.75); ax.axis('off')
# cielo degradado
cielo = np.linspace(0, 1, 256)[:, None]
ax.imshow(cielo, extent=[-1.75, 1.75, -0.22, 1.75], origin='lower', aspect='auto', zorder=0,
          cmap=matplotlib.colors.LinearSegmentedColormap.from_list('c', ['#cfe6f5', '#5d9fd3']))
sol = Circle((0.55, 1.52), 0.10, color='#fff4c9', zorder=0.5); ax.add_patch(sol)
for cx, cy, s in ((-0.55, 1.60, 0.8), (0.75, 1.45, 0.55), (-1.55, 1.02, 0.5)):
    for dx, dy, r in ((0, 0, .12), (.12, .03, .15), (.26, 0, .11), (.13, -.04, .1)):
        ax.add_patch(Ellipse((cx + dx * s * 2, cy + dy * s), r * s * 2.6, r * s * 1.2, color='white', alpha=0.85, zorder=0.6))

xs = np.linspace(-1.75, 1.75, 400)
mar_fondo = Polygon(np.zeros((3, 2)), closed=True, color='#2f6f9f', zorder=1)
mar_frente = Polygon(np.zeros((3, 2)), closed=True, color='#1d4f7a', zorder=6, alpha=0.95)
espuma, = ax.plot([], [], color='#e8f4fb', lw=2.2, zorder=6.1)
ax.add_patch(mar_fondo); ax.add_patch(mar_frente)

# barco (coordenadas locales: cubierta en y=0)
casco = Polygon([(-1.05, 0.0), (1.20, 0.0), (0.95, -0.42), (-0.90, -0.42)], closed=True, color='#263547', zorder=3)
franja = Polygon([(-1.03, -0.05), (1.17, -0.05), (1.135, -0.10), (-1.01, -0.10)], closed=True, color='#c9473c', zorder=3.1)
borda = Rectangle((-1.05, -0.01), 2.25, 0.03, color='#e9e6df', zorder=3.2)
cabina = Polygon([(-0.98, 0.0), (-0.98, 0.34), (-0.62, 0.34), (-0.52, 0.0)], closed=True, color='#e9e6df', zorder=3.2)
ventanas = [Rectangle((-0.93 + 0.12 * i, 0.20), 0.08, 0.08, color='#5d9fd3', zorder=3.3) for i in range(3)]
mastil = Rectangle((-0.83, 0.34), 0.02, 0.30, color='#9aa4ad', zorder=3.2)
bandera = Polygon([(-0.81, 0.64), (-0.66, 0.60), (-0.81, 0.56)], closed=True, color='#eb6834', zorder=3.3)
pad = Rectangle((-0.30, 0.0), 0.60, 0.025, color='#f2c14e', zorder=3.4)
pad_h = ax.text(0, 0.03, 'H', ha='center', va='bottom', fontsize=11, fontweight='bold', color='#263547', zorder=3.5)
partes_barco = [casco, franja, borda, cabina, *ventanas, mastil, bandera, pad]
for p in partes_barco:
    ax.add_patch(p)
ax.text(0.45, -0.115, 'PLATAFORMA', ha='center', fontsize=9, color='#cfd6dd', zorder=3.5, fontweight='bold')
txt_barco = ax.texts[-1]

# dron F450 visto de lado (coordenadas locales: marcador en (0,0))
cuerpo = FancyBboxPatch((-0.07, -0.04), 0.14, 0.07, boxstyle='round,pad=0.005,rounding_size=0.02', color='#20242a', zorder=8)
brazos = Rectangle((-0.23, -0.01), 0.46, 0.02, color='#c9473c', zorder=7.9)
motores = [Rectangle((sx * 0.225 - 0.018, 0.01), 0.036, 0.04, color='#3a3f47', zorder=8) for sx in (-1, 1)]
helices = [Ellipse((sx * 0.225, 0.06), 0.24, 0.018, color='#9ec9e8', alpha=0.6, zorder=8.1) for sx in (-1, 1)]
patas = [Polygon([(sx * 0.06, -0.04), (sx * 0.10, -H_PATAS), (sx * 0.085, -H_PATAS), (sx * 0.045, -0.04)], closed=True, color='#20242a', zorder=7.8) for sx in (-1, 1)]
esquis = Rectangle((-0.13, -H_PATAS - 0.012), 0.26, 0.012, color='#20242a', zorder=7.8)
partes_dron = [brazos, cuerpo, *motores, *helices, *patas, esquis]
for p in partes_dron:
    ax.add_patch(p)
sombra = Ellipse((0, 0), 0.4, 0.04, color='black', alpha=0.0, zorder=3.6); ax.add_patch(sombra)
estela, = ax.plot([], [], color='white', lw=1.2, alpha=0.7, zorder=7, ls=(0, (2, 2)))

# panel de datos
panel = FancyBboxPatch((-1.70, 1.20), 1.12, 0.50, boxstyle='round,pad=0.01,rounding_size=0.04',
                       color='white', alpha=0.88, zorder=10); ax.add_patch(panel)
ax.text(-1.66, 1.67, titulo, fontsize=13, fontweight='bold', color='#0b0b0b', va='top', zorder=11)
hud = ax.text(-1.66, 1.57, '', fontsize=11.5, color='#0b0b0b', va='top', zorder=11, family='DejaVu Sans Mono', linespacing=1.5)
ax.text(1.72, -0.20, 'Datos Vicon reales · trayectoria relativa a la plataforma · altura de la plataforma = oleaje',
        ha='right', va='bottom', fontsize=9, color='white', zorder=11, alpha=0.9)
lento_txt = ax.text(0.0, 1.70, '', ha='center', va='top', fontsize=13, fontweight='bold', color='#0b0b0b', zorder=11)

# vista superior (inset)
axi = fig.add_axes([0.765, 0.62, 0.215, 0.33])
axi.set_xlim(-0.5, 0.5); axi.set_ylim(-0.5, 0.5); axi.set_aspect('equal')
axi.set_facecolor('white'); axi.set_zorder(20)
axi.add_patch(Rectangle((-0.30, -0.30), 0.60, 0.60, color='#f2c14e', alpha=0.6))
axi.text(0, 0, 'H', ha='center', va='center', fontsize=20, fontweight='bold', color='#263547', alpha=0.5)
axi.add_patch(Circle((0, 0), 0.10, fill=False, ec='#263547', lw=1, ls=(0, (3, 2))))
axi.set_xticks([-0.4, 0, 0.4], ['-40', '0', '40']); axi.set_yticks([-0.4, 0, 0.4], ['-40', '0', '40'])
axi.tick_params(labelsize=8, colors='#52514e'); axi.set_title('vista superior [cm]', fontsize=9.5, color='#0b0b0b')
for s in axi.spines.values():
    s.set_color('#9aa4ad')
rastro_i, = axi.plot([], [], color='#2a78d6', lw=1.2, alpha=0.8)
punto_i, = axi.plot([], [], 'o', color='#2a78d6', ms=8, mec='white', mew=1.5)

grande = ax.text(0, 1.05, '', ha='center', va='center', fontsize=30, fontweight='bold', color='white', zorder=12,
                 bbox=dict(boxstyle='round,pad=0.5', fc='#1baf7a', ec='none', alpha=0.0))

def mar(tc, fase_extra):
    dzb = zb(tc) - zb_med
    nivel = zb_med * 0.4 - 0.13   # mar: superficie ~25 cm bajo la cubierta
    ola = 0.05 * np.sin(2 * np.pi * xs / 1.4 - 1.7 * tc + fase_extra) + 0.025 * np.sin(2 * np.pi * xs / 0.55 + 2.9 * tc)
    sube = dzb * np.cos(np.pi * xs / 3.2)   # la ola que levanta al barco
    return nivel + ola + sube, nivel

hist = []
def dibujar(tc, estado):
    xb, yb_ = bx(tc), by(tc)
    z_cub = zb(tc) - zb_med * 0.6     # cubierta: misma altura relativa al dron que la real
    yy, nivel = mar(tc, 4.0 * xb)
    mar_fondo.set_xy(np.r_[np.c_[xs, yy + 0.06], [[1.75, -0.3], [-1.75, -0.3]]])
    mar_frente.set_xy(np.r_[np.c_[xs, yy - 0.12], [[1.75, -0.3], [-1.75, -0.3]]])
    espuma.set_data(xs, yy - 0.12)
    # balanceo visual del barco según la pendiente de la ola (solo estética)
    dzb_dt = (zb(tc + 0.05) - zb(tc - 0.05)) / 0.1
    ang = np.clip(-dzb_dt * 12, -4, 4)
    tr_b = Affine2D().rotate_deg(ang).translate(0, z_cub) + ax.transData
    for p in partes_barco:
        p.set_transform(tr_b)
    pad_h.set_transform(tr_b); txt_barco.set_transform(tr_b)
    # dron
    x_d = ex(tc); z_d = zd(tc) - zb_med * 0.6
    if estado == 'posado':
        z_d = z_cub + H_PATAS
    th = np.degrees(pit(tc))
    tr_d = Affine2D().rotate_deg(-th).translate(x_d, z_d) + ax.transData
    for p in partes_dron:
        p.set_transform(tr_d)
    giro = 0.2 + 0.8 * abs(np.sin(tc * 61))
    for hp in helices:
        hp.width = 0.24 * (giro if estado != 'posado' else 1.0)
        hp.set_alpha(0.55 if estado != 'posado' else 0.25)
    altura = z_d - H_PATAS - z_cub
    sombra.set_center((x_d, z_cub + 0.012)); sombra.set_alpha(float(np.clip(0.35 - altura * 0.25, 0.04, 0.35)))
    sombra.set_transform(ax.transData)
    hist.append((x_d, z_d, ex(tc), ey(tc)))
    hh = np.array(hist[-90:])
    estela.set_data(hh[:, 0], hh[:, 1])
    hi = np.array(hist[-240:])
    rastro_i.set_data(hi[:, 2], hi[:, 3]); punto_i.set_data([hi[-1, 2]], [hi[-1, 3]])
    e = np.hypot(ex(tc), ey(tc))
    hrel = max(zd(tc) - zb(tc) - H_PATAS, 0.0) if estado != 'posado' else 0.0
    hud.set_text(f't            {tc - T0:5.1f} s\n'
                 f'altura patas {hrel*100:5.0f} cm\n'
                 f'error horiz. {e*100:5.0f} cm\n'
                 f'oleaje       {(zb(tc)-zb_med)*100:+5.1f} cm')

cuadros = []
def capturar():
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    cuadros_cb(img)

vw = cv2.VideoWriter(salida + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
gif = []
def cuadros_cb(img):
    vw.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    if len(cuadros) % 2 == 0:
        gif.append(Image.fromarray(img).resize((W // 2, H // 2), Image.LANCZOS))
    cuadros.append(1)

# intro
for i in range(N_INTRO):
    dibujar(T0 + i / FPS * 0.0, 'vuelo'); hist.clear()
    grande.set_text(titulo); grande.get_bbox_patch().set_alpha(0.85); grande.set_position((0.45, 0.85))
    capturar()
grande.set_text(''); grande.get_bbox_patch().set_alpha(0.0)
for tc in tiempos:
    estado = 'posado' if tc > t_cont + 0.05 else 'vuelo'
    lento_txt.set_text('cámara lenta 0.5×' if (t_cont - LENTO_SEG) <= tc <= t_cont + 0.6 else '')
    dibujar(tc, estado)
    if tc >= t_cont:
        grande.set_text(f'¡Contacto!  error {e_cont*100:.0f} cm'); grande.get_bbox_patch().set_alpha(0.9)
        grande.set_position((0, 1.05))
    capturar()
lento_txt.set_text('')
for i in range(N_FINAL):
    dibujar(min(tiempos[-1] + i / FPS * 0.0, T1), 'posado')
    capturar()
vw.release()
gif[0].save(salida + '.gif', save_all=True, append_images=gif[1:], duration=int(2000 / FPS), loop=0, optimize=True)
Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3]).save(salida + '_final.png')
print('cuadros', len(cuadros), 'duración %.1f s' % (len(cuadros) / FPS))
