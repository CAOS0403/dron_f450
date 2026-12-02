"""Animación 3D: barco con oleaje (plataforma) y dron aterrizando, con datos Vicon reales.
Reales: posición 3D del dron y de la plataforma, orientación completa del dron, yaw de la plataforma.
Decorativo: forma del barco, mar y balanceo.
Uso: python3 -I animacion_3d.py <archivo.npz> <t_ini> <t_fin> <salida_sin_ext> [titulo]"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
from matplotlib.colors import LightSource
import cv2
from PIL import Image
from comun import cargar, yaw

f, T0, T1, salida = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
titulo = sys.argv[5] if len(sys.argv) > 5 else 'Aterrizaje sobre plataforma con oleaje'
FPS, W, H = 30, 1280, 720
H_PATAS = 0.19
LENTO_SEG = 2.5

v = cargar(f, gap_dron=2.0, gap_base=3.0)
t, D, B = v['t'], v['dron'], v['base']
m = (t >= T0 - 1.5) & (t <= T1 + 1.5)
t, D, B = t[m], D[m], B[m]

def serie(x):
    ok = ~np.isnan(x)
    return lambda tt: np.interp(tt, t[ok], x[ok])

dx, dy, dz = (serie(D[:, k]) for k in range(3))
qd = [serie(D[:, k]) for k in range(3, 7)]
bx, by, bz = (serie(B[:, k]) for k in range(3))
# yaw de la plataforma (continuo) suavizado
yb_raw = np.unwrap(np.nan_to_num(yaw(B[:, 3:7])))
yb_raw[np.isnan(B[:, 3])] = np.nan
ybs = serie(yb_raw)
# centro de cámara: posición de la plataforma suavizada
def centro(tc):
    ts = np.linspace(tc - 1.0, tc + 1.0, 21)
    return np.array([bx(ts).mean(), by(ts).mean()])
zb_med = np.nanmean(B[:, 2])

def quat_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])

def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def Rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

# contacto
tt = np.arange(T0, T1, 0.01)
hrel = dz(tt) - bz(tt)
k = np.where(hrel <= H_PATAS + 0.005)[0]
t_cont = tt[k[0]] if len(k) else T1
e_cont = np.hypot(dx(t_cont) - bx(t_cont), dy(t_cont) - by(t_cont))
print(f'contacto t={t_cont:.2f}  error {e_cont*100:.1f} cm')

tiempos, tc = [], T0
while tc < T1:
    tiempos.append(tc)
    tc += (0.5 if (t_cont - LENTO_SEG) <= tc <= t_cont + 0.6 else 1.0) / FPS
tiempos = np.array(tiempos)

# --- modelos -----------------------------------------------------------
# barco en coordenadas locales: cubierta en z=0, proa hacia +x
L, Wb, P = 1.9, 0.95, 0.26
def caja(x0, x1, y0, y1, z0, z1):
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    caras = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]
    return [v[c] for c in caras]

popa, proa = -0.80, 0.80
casco_top = np.array([[popa, -Wb/2, 0], [proa, -Wb/2, 0], [proa + 0.35, 0, 0], [proa, Wb/2, 0], [popa, Wb/2, 0]])
casco_bot = np.array([[popa + 0.12, -Wb/2 + 0.12, -P], [proa - 0.05, -Wb/2 + 0.14, -P], [proa + 0.18, 0, -P + 0.08],
                      [proa - 0.05, Wb/2 - 0.14, -P], [popa + 0.12, Wb/2 - 0.12, -P]])
casco = [casco_bot] + [np.array([casco_top[i], casco_top[(i+1) % 5], casco_bot[(i+1) % 5], casco_bot[i]]) for i in range(5)]
cubierta = [casco_top + [0, 0, 0.002]]
franja = [np.array([casco_top[i] + [0, 0, -0.06], casco_top[(i+1) % 5] + [0, 0, -0.06],
                    casco_top[(i+1) % 5] + [0, 0, -0.11], casco_top[i] + [0, 0, -0.11]]) for i in range(5)]
cabina = caja(-0.78, -0.48, -0.30, 0.30, 0.0, 0.32)
ventana = [np.array([[-0.475, -0.22, 0.17], [-0.475, 0.22, 0.17], [-0.475, 0.22, 0.27], [-0.475, -0.22, 0.27]])]
pad = [np.array([[-0.30, -0.30, 0.006], [0.30, -0.30, 0.006], [0.30, 0.30, 0.006], [-0.30, 0.30, 0.006]])]
letra_h = [np.array([[-0.10, -0.08, 0.01], [0.10, -0.08, 0.01]]), np.array([[-0.10, 0.08, 0.01], [0.10, 0.08, 0.01]]),
           np.array([[0, -0.08, 0.01], [0, 0.08, 0.01]])]
mastil = [np.array([[-0.63, 0, 0.32], [-0.63, 0, 0.68]])]
bandera = [np.array([[-0.63, 0, 0.68], [-0.63, 0.16, 0.64], [-0.63, 0, 0.60]])]
partes_barco = [(casco, '#263547'), (franja, '#c9473c'), (cubierta, '#d9d4c7'), (cabina, '#eceae4'),
                (ventana, '#5d9fd3'), (pad, '#f2c14e'), (bandera, '#eb6834')]

# dron F450 (X), coordenadas del cuerpo con el marcador en el origen
ARM = 0.225
ang_br = np.radians([45, 135, 225, 315])
motores = np.c_[ARM * np.cos(ang_br), ARM * np.sin(ang_br), np.full(4, 0.02)]
def disco(c, r, n=18, z=0.0):
    a = np.linspace(0, 2*np.pi, n, endpoint=False)
    return np.c_[c[0] + r*np.cos(a), c[1] + r*np.sin(a), np.full(n, c[2] + z)]
helices = [disco(mo, 0.12, z=0.04) for mo in motores]
cuerpo = caja(-0.08, 0.08, -0.06, 0.06, -0.04, 0.03)
patas = [np.array([[sx*0.07, sy*0.05, -0.04], [sx*0.10, sy*0.10, -H_PATAS]]) for sx in (-1, 1) for sy in (-1, 1)]
esquis = [np.array([[-0.13, sy*0.10, -H_PATAS], [0.13, sy*0.10, -H_PATAS]]) for sy in (-1, 1)]
brazos = [np.array([[0, 0, 0.0], mo]) for mo in motores]

# --- figura -------------------------------------------------------------
fig = plt.figure(figsize=(W/100, H/100), dpi=100)
bg = fig.add_axes([0, 0, 1, 1]); bg.axis('off')
bg.imshow(np.linspace(1, 0, 256)[:, None], aspect='auto', extent=[0, 1, 0, 1],
          cmap=matplotlib.colors.LinearSegmentedColormap.from_list('c', ['#d7ebf7', '#4f8fc6']))
ax = fig.add_axes([-0.4, -0.95, 1.8, 2.6], projection='3d', computed_zorder=False)
ax.set_facecolor((0, 0, 0, 0)); ax.axis('off')
R_VISTA = 1.85
R_MAR = 5.0
ax.set_proj_type('persp', focal_length=0.45)
ax.set_box_aspect((1, 1, 0.62))

hud = fig.text(0.02, 0.96, '', fontsize=12, family='DejaVu Sans Mono', va='top', color='#0b0b0b',
               bbox=dict(boxstyle='round,pad=0.6', fc='white', ec='none', alpha=0.88), linespacing=1.5)
fig.text(0.02, 0.985, '', fontsize=1)
tit = fig.text(0.5, 0.965, titulo, ha='center', va='top', fontsize=17, fontweight='bold', color='white',
               bbox=dict(boxstyle='round,pad=0.45', fc='#263547', ec='none', alpha=0.85))
pie = fig.text(0.98, 0.015, 'Datos Vicon reales: posición y orientación del dron, posición y altura de la plataforma (oleaje). Barco y mar: ilustrativos.',
               ha='right', va='bottom', fontsize=10, color='white',
               bbox=dict(boxstyle='round,pad=0.3', fc='#263547', ec='none', alpha=0.6))
lento = fig.text(0.98, 0.96, '', ha='right', va='top', fontsize=14, fontweight='bold', color='#0b0b0b')
banner = fig.text(0.5, 0.80, '', ha='center', va='center', fontsize=28, fontweight='bold', color='white',
                  bbox=dict(boxstyle='round,pad=0.5', fc='#1baf7a', ec='none', alpha=0.0))

ls = LightSource(azdeg=315, altdeg=45)
NG = 72
estela = []

def transformar(puntos, R, p):
    return puntos @ R.T + p

def dibujar(tc, posado, frac):
    ax.cla(); ax.axis('off')
    c = centro(tc)
    ax.set_xlim(c[0] - R_VISTA, c[0] + R_VISTA); ax.set_ylim(c[1] - R_VISTA, c[1] + R_VISTA)
    ax.set_zlim(zb_med - 1.1, zb_med - 1.1 + 2 * R_VISTA * 0.62)
    # cámara: órbita lenta y acercamiento al final
    ax.view_init(elev=19 - 6 * frac, azim=-60 + 75 * frac)
    # mar
    gx = np.linspace(c[0] - R_MAR, c[0] + R_MAR, NG); gy = np.linspace(c[1] - R_MAR, c[1] + R_MAR, NG)
    X, Y = np.meshgrid(gx, gy)
    dzb = bz(tc) - zb_med
    r2 = (X - bx(tc))**2 + (Y - by(tc))**2
    Z = (zb_med - 0.19 + 0.045 * np.sin(2*np.pi*(0.8*X + 0.5*Y)/1.3 - 1.6*tc)
         + 0.02 * np.sin(2*np.pi*(-0.4*X + 0.9*Y)/0.6 + 2.6*tc) + dzb * np.exp(-r2 / 1.2))
    rgb = ls.shade(Z, cmap=matplotlib.colors.LinearSegmentedColormap.from_list('m', ['#123d63', '#2f78b0', '#a9d4ef']),
                   vert_exag=8, blend_mode='soft')
    ax.plot_surface(X, Y, Z, facecolors=rgb, rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False, zorder=1)
    # barco
    yb = ybs(tc)
    dzdt = (bz(tc + 0.05) - bz(tc - 0.05)) / 0.1
    Rb = Rz(yb) @ Rx(np.radians(np.clip(dzdt * 10, -3, 3)))
    pb = np.array([bx(tc), by(tc), bz(tc)])
    for caras, col in partes_barco:
        polys = [transformar(cf, Rb, pb) for cf in caras]
        ax.add_collection3d(Poly3DCollection(polys, facecolor=col, edgecolor=col, linewidths=0.3, zorder=3))
    lin = [transformar(s, Rb, pb) for s in letra_h]
    ax.add_collection3d(Line3DCollection(lin, colors='#263547', linewidths=3, zorder=4))
    ax.add_collection3d(Line3DCollection([transformar(s, Rb, pb) for s in mastil], colors='#9aa4ad', linewidths=2, zorder=4))
    # dron
    pd = np.array([dx(tc), dy(tc), dz(tc)])
    if posado:
        pd[2] = bz(tc) + H_PATAS
    Rd = quat_R(np.array([q(tc) for q in qd]))
    estela.append(pd.copy())
    e = np.array(estela[-120:])
    ax.plot(e[:, 0], e[:, 1], e[:, 2], color='white', lw=1.4, alpha=0.8, zorder=5)
    # línea vertical a la cubierta (ayuda a ver la altura)
    if not posado:
        ax.plot([pd[0], pd[0]], [pd[1], pd[1]], [bz(tc) + 0.01, pd[2] - H_PATAS], color='#0b0b0b', lw=0.8, ls=(0, (3, 3)), zorder=5)
        ax.scatter([pd[0]], [pd[1]], [bz(tc) + 0.012], s=60, color='black', alpha=0.35, zorder=4.5, depthshade=False)
    ax.add_collection3d(Poly3DCollection([transformar(cf, Rd, pd) for cf in cuerpo], facecolor='#20242a', edgecolor='#20242a', zorder=7))
    ax.add_collection3d(Line3DCollection([transformar(s, Rd, pd) for s in brazos], colors=['#c9473c', '#c9473c', '#20242a', '#20242a'], linewidths=4, zorder=7))
    ax.add_collection3d(Line3DCollection([transformar(s, Rd, pd) for s in patas + esquis], colors='#20242a', linewidths=2.2, zorder=7))
    ax.add_collection3d(Poly3DCollection([transformar(h, Rd, pd) for h in helices], facecolor='#cfe6f5',
                                         edgecolor='#9ec9e8', alpha=0.25 if posado else 0.55, linewidths=0.6, zorder=8))
    err = np.hypot(pd[0] - bx(tc), pd[1] - by(tc))
    ha = 0.0 if posado else max(dz(tc) - bz(tc) - H_PATAS, 0)
    hud.set_text(f't            {tc - T0:5.1f} s\n'
                 f'altura patas {ha*100:5.0f} cm\n'
                 f'error horiz. {err*100:5.0f} cm\n'
                 f'oleaje       {dzb*100:+5.1f} cm')

vw = cv2.VideoWriter(salida + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
gif, n = [], [0]
def capturar():
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    vw.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    if n[0] % 2 == 0:
        gif.append(Image.fromarray(img).resize((W // 2, H // 2), Image.LANCZOS))
    n[0] += 1

dur = tiempos[-1] - tiempos[0]
for tc in tiempos:
    frac = (tc - T0) / dur
    posado = tc > t_cont + 0.05
    lento.set_text('cámara lenta 0.5×' if (t_cont - LENTO_SEG) <= tc <= t_cont + 0.6 else '')
    dibujar(tc, posado, frac)
    if tc >= t_cont:
        banner.set_text(f'¡Contacto!  error {e_cont*100:.0f} cm'); banner.get_bbox_patch().set_alpha(0.9)
    capturar()
    if n[0] % 60 == 0:
        print('cuadro', n[0], '/', len(tiempos), flush=True)
lento.set_text('')
# final: la cámara sigue girando con el dron posado
for i in range(int(3.0 * FPS)):
    dibujar(tiempos[-1], True, 1.0 + i / (3.0 * FPS) * 0.25)
    capturar()
vw.release()
gif[0].save(salida + '.gif', save_all=True, append_images=gif[1:], duration=int(2000 / FPS), loop=0, optimize=True)
print('cuadros', n[0], 'duración %.1f s' % (n[0] / FPS))
