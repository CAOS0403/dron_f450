"""Genera las gráficas del reporte a partir de los .npz de Vicon.
Uso: python3 -I graficas.py <carpeta_datos> <carpeta_salida>"""
import sys, os, csv
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from comun import cargar, archivos, suavizar, rpy

# --- estilo -------------------------------------------------------------
C_DRON, C_BASE, C_REL = '#2a78d6', '#eb6834', '#1baf7a'
C_X, C_Y = '#6250d6', '#e87ba4'
TXT, TXT2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
plt.rcParams.update({
    'figure.facecolor': '#ffffff', 'axes.facecolor': '#ffffff', 'savefig.facecolor': '#ffffff',
    'axes.edgecolor': '#b9b8b3', 'axes.labelcolor': TXT2, 'xtick.color': TXT2, 'ytick.color': TXT2,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
    'axes.spines.top': False, 'axes.spines.right': False,
    'font.size': 11, 'axes.titlesize': 12.5, 'axes.titleweight': 'bold', 'axes.titlecolor': TXT,
    'axes.titlelocation': 'left', 'lines.linewidth': 1.8, 'legend.frameon': False,
    'figure.dpi': 100, 'savefig.dpi': 200, 'savefig.bbox': 'tight',
})

H_PATAS = 0.20     # z del marcador del dron cuando está posado en el piso (~0.19 m)
E_CONV = 0.30      # error horizontal para considerar que ya alcanzó la plataforma

def analizar(v):
    t, D, B = v['t'], v['dron'], v['base']
    z0 = np.nanmedian(D[:100, 2])
    aire = D[:, 2] > z0 + 0.15
    i_desp = int(np.argmax(aire))
    i_fin = len(aire) - 1 - int(np.argmax(aire[::-1]))
    ex, ey = D[:, 0] - B[:, 0], D[:, 1] - B[:, 1]
    e = np.hypot(ex, ey)
    h = D[:, 2] - B[:, 2]
    conv = np.where((e < E_CONV) & aire)[0]
    i_conv = int(conv[0]) if len(conv) else i_desp
    seg = np.zeros(len(t), bool); seg[i_conv:i_fin] = True
    seg &= (h > 0.40) & ~np.isnan(e)
    # contacto con la plataforma: patas a la altura de la cubierta, encima de ella y lejos del piso
    cont = np.where(~np.isnan(e) & (h <= H_PATAS) & (e < 0.35) & (D[:, 2] > z0 + 0.20)
                    & (np.arange(len(t)) > i_conv))[0]
    piso = np.where(aire[:-1] & ~aire[1:])[0]
    r_piso = None
    i_cont = int(cont[0]) if len(cont) else None
    zb = B[:, 2]
    r = dict(ex=ex, ey=ey, e=e, h=h, i_desp=i_desp, i_fin=i_fin, i_conv=i_conv, seg=seg, i_cont=i_cont)
    r['t_desp'], r['t_fin'], r['t_conv'] = t[i_desp], t[i_fin], t[i_conv]
    r['dur'] = t[i_fin] - t[i_desp]
    es = e[seg]
    r['rms'] = float(np.sqrt(np.mean(es ** 2))) if len(es) else np.nan
    r['media'] = float(np.mean(es)) if len(es) else np.nan
    r['p95'] = float(np.percentile(es, 95)) if len(es) else np.nan
    r['dentro_20'] = float(np.mean(es < 0.20) * 100) if len(es) else np.nan
    r['t_seg'] = len(es) / 50.0
    r['h_med'] = float(np.nanmedian(h[seg])) if len(es) else np.nan
    r['e_cont'] = float(e[i_cont]) if i_cont is not None else np.nan
    r['t_cont'] = float(t[i_cont]) if i_cont is not None else np.nan
    # distancia horizontal a la plataforma cuando el dron quedó en el piso
    zf = D[:, 2] < z0 + 0.06
    fin_piso = np.where(zf & (np.arange(len(t)) > i_desp) & ~np.isnan(D[:, 0]))[0]
    if len(fin_piso):
        k = fin_piso[0]; bx = B[:, 0][~np.isnan(B[:, 0])]
        kb = np.where(~np.isnan(B[:k + 1, 0]))[0]
        r['d_piso'] = float(np.hypot(*(D[k, :2] - B[kb[-1], :2]))) if len(kb) else np.nan
        r['t_piso'] = float(t[k])
    else:
        r['d_piso'] = r['t_piso'] = np.nan
    r['base_amp'] = float((np.nanpercentile(zb, 95) - np.nanpercentile(zb, 5)) / 2)
    r['z_max'] = float(np.nanmax(D[:, 2]))
    r['vz_ola'] = vel_base(v)
    r['vz_p95'] = float(np.percentile(np.abs(r['vz_ola']), 95)) if len(r['vz_ola']) else np.nan
    return r

def vel_base(v):
    """Velocidad vertical de la plataforma con muestras consecutivas reales (sin huecos)."""
    tb, zb = v['raw']['tb'], v['raw']['Pb'][:, 2]
    ok = ~np.isnan(zb)
    tb, zb = tb[ok], zb[ok]
    if len(tb) < 10:
        return np.array([])
    dt = tb[5:] - tb[:-5]; dz = zb[5:] - zb[:-5]
    m = dt < 0.07
    return dz[m] / dt[m]

def etiqueta(i, v):
    hh = v['nombre'][-8:-3].replace('_', ':')
    return f'Vuelo {i + 1} ({hh})'

# --- figuras por vuelo --------------------------------------------------
def fig_vuelo(i, v, r, out):
    t, D, B = v['t'], v['dron'], v['base']
    lab = etiqueta(i, v)
    fig = plt.figure(figsize=(15, 9.5))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.35, 1.35, 1], hspace=0.32, wspace=0.28)
    ax1 = fig.add_subplot(gs[0, :2]); ax2 = fig.add_subplot(gs[1, :2], sharex=ax1)
    ax3 = fig.add_subplot(gs[0, 2]); ax4 = fig.add_subplot(gs[1, 2], projection='3d')

    for a in (ax1, ax2):
        a.axvspan(r['t_conv'], r['t_fin'], color='#f1f0ec', zorder=0, lw=0)
    ax1.plot(t, D[:, 2], color=C_DRON, label='Altura del dron')
    ax1.plot(t, B[:, 2], color=C_BASE, label='Altura de la plataforma')
    ax1.plot(t, r['h'], color=C_REL, lw=1.4, label='Altura relativa (dron − plataforma)')
    ax1.axhline(H_PATAS, color=TXT2, lw=1, ls=(0, (4, 3)))
    ax1.text(t[-1], H_PATAS + 0.03, 'altura de patas', ha='right', va='bottom', color=TXT2, fontsize=9)
    if r['i_cont'] is not None:
        ax1.plot(r['t_cont'], r['h'][r['i_cont']], 'o', ms=9, color=C_REL, mec='white', mew=2, zorder=5)
        ax1.annotate(f'contacto\nerror XY = {r["e_cont"]*100:.0f} cm', (r['t_cont'], r['h'][r['i_cont']]),
                     xytext=(-12, -38), textcoords='offset points', ha='right', fontsize=9.5, color=TXT,
                     arrowprops=dict(arrowstyle='-', color=TXT2, lw=0.8))
    ax1.set_ylabel('z [m]'); ax1.set_title('Altura')
    ax1.legend(loc='upper left', ncol=3, fontsize=9.5)
    ax1.set_ylim(min(-0.5, np.nanmin(r['h']) - 0.05), np.nanmax(D[:, 2]) + 0.45)

    ax2.plot(t, r['ex'], color=C_X, lw=1.2, label='error en x')
    ax2.plot(t, r['ey'], color=C_Y, lw=1.2, label='error en y')
    ax2.plot(t, r['e'], color=TXT, lw=1.8, label='error horizontal |e|')
    ax2.axhline(0, color='#b9b8b3', lw=1)
    ax2.set_ylim(-1.2, 1.6); ax2.set_xlabel('tiempo [s]'); ax2.set_ylabel('dron − plataforma [m]')
    ax2.set_title('Error de seguimiento horizontal')
    ax2.legend(loc='upper right', ncol=3, fontsize=9.5)
    ax2.text(0.01, 0.04, f'zona gris = seguimiento  ·  RMS {r["rms"]*100:.0f} cm  ·  media {r["media"]*100:.0f} cm  ·  P95 {r["p95"]*100:.0f} cm',
             transform=ax2.transAxes, fontsize=9.5, color=TXT2)
    ax1.set_xlim(t[0], t[-1])

    ax3.plot(B[:, 0], B[:, 1], color=C_BASE, lw=2.2, label='plataforma')
    ax3.plot(D[:, 0], D[:, 1], color=C_DRON, lw=1.2, label='dron')
    ok = np.where(~np.isnan(D[:, 0]))[0]
    ax3.plot(D[ok[0], 0], D[ok[0], 1], 's', color=C_DRON, ms=8, mec='white', mew=1.5)
    ax3.plot(D[ok[-1], 0], D[ok[-1], 1], 'v', color=C_DRON, ms=9, mec='white', mew=1.5)
    ax3.set_aspect('equal', 'datalim'); ax3.set_xlabel('x [m]'); ax3.set_ylabel('y [m]')
    ax3.set_title('Vista superior')
    ax3.legend(handles=[Line2D([], [], color=C_BASE, lw=2.2, label='plataforma'),
                        Line2D([], [], color=C_DRON, lw=1.2, label='dron'),
                        Line2D([], [], color=C_DRON, marker='s', ls='', label='inicio'),
                        Line2D([], [], color=C_DRON, marker='v', ls='', label='fin')], fontsize=9, loc='best')

    ax4.plot(B[:, 0], B[:, 1], B[:, 2], color=C_BASE, lw=2)
    ax4.plot(D[:, 0], D[:, 1], D[:, 2], color=C_DRON, lw=1)
    ax4.set_xlabel('x [m]'); ax4.set_ylabel('y [m]'); ax4.set_zlabel('z [m]')
    ax4.set_title('Trayectoria 3D', loc='left', pad=0)
    ax4.view_init(24, -58)
    fig.suptitle(f'{lab} — seguimiento y aterrizaje sobre plataforma con oleaje', x=0.07, ha='left',
                 fontsize=15, fontweight='bold', color=TXT)
    fig.text(0.07, 0.935, f'Duración en aire {r["dur"]:.0f} s · datos Vicon a 100 Hz · '
             f'oleaje ±{r["base_amp"]*100:.0f} cm, vel. vertical P95 {r["vz_p95"]*100:.0f} cm/s', color=TXT2, fontsize=10.5)
    fig.savefig(os.path.join(out, f'vuelo{i+1}_resumen.png')); plt.close(fig)

def fig_descenso(i, v, r, out):
    t, D, B = v['t'], v['dron'], v['base']
    t1 = r['t_fin'] + 0.5
    t0 = t1 - 18
    m = (t >= t0) & (t <= t1)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    a1.plot(t[m], D[m, 2], color=C_DRON, label='dron')
    a1.plot(t[m], B[m, 2], color=C_BASE, label='plataforma')
    a1.fill_between(t[m], B[m, 2], B[m, 2] + H_PATAS, color=C_BASE, alpha=0.12, lw=0, label='zona de contacto')
    a1.set_ylabel('z [m]'); a1.legend(ncol=3, loc='upper right'); a1.set_title('Altura en el descenso final')
    a2.plot(t[m], r['e'][m] * 100, color=TXT)
    a2.set_ylabel('error horizontal [cm]'); a2.set_xlabel('tiempo [s]'); a2.set_ylim(bottom=0)
    a2.set_title('Error horizontal dron–plataforma')
    if r['i_cont'] is not None and t0 <= r['t_cont'] <= t1:
        for a in (a1, a2):
            a.axvline(r['t_cont'], color=C_REL, lw=1.5, ls=(0, (4, 3)))
        a2.annotate(f'contacto: {r["e_cont"]*100:.0f} cm', (r['t_cont'], r['e_cont'] * 100),
                    xytext=(10, 40), textcoords='offset points', fontsize=10, color=TXT,
                    arrowprops=dict(arrowstyle='-', color=TXT2, lw=0.8))
    fig.suptitle(f'{etiqueta(i, v)} — descenso final', x=0.07, ha='left', fontsize=14, fontweight='bold')
    fig.tight_layout()
    fig.savefig(os.path.join(out, f'vuelo{i+1}_descenso.png')); plt.close(fig)

# --- comparativas -------------------------------------------------------
def fig_comparativas(V, R, out):
    labs = [etiqueta(i, v) for i, v in enumerate(V)]
    n = len(V); x = np.arange(n)

    # 1. distribución del error de seguimiento
    fig, ax = plt.subplots(figsize=(10, 5.2))
    datos = [r['e'][r['seg']] * 100 for r in R]
    bp = ax.boxplot(datos, positions=x, widths=0.5, patch_artist=True, showfliers=False,
                    medianprops=dict(color=TXT, lw=2), whiskerprops=dict(color=TXT2),
                    capprops=dict(color=TXT2), boxprops=dict(facecolor=C_DRON, alpha=0.85, edgecolor='white'))
    for k, r in enumerate(R):
        ax.plot(k, r['rms'] * 100, 'D', color=C_BASE, ms=8, mec='white', mew=1.5, zorder=5)
        ax.text(k + 0.3, r['rms'] * 100, f'{r["rms"]*100:.0f}', va='center', fontsize=9.5, color=TXT)
    ax.set_xticks(x, labs); ax.set_ylabel('error horizontal [cm]')
    ax.set_title('Error de seguimiento horizontal por vuelo (fase de seguimiento)')
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=C_DRON, alpha=0.85, label='caja: P25–P75, línea = mediana, bigotes 1.5·IQR'),
                       Line2D([], [], marker='D', color=C_BASE, ls='', label='RMS')], loc='upper left', fontsize=9.5)
    ax.grid(axis='x', visible=False)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'comparativa_error_seguimiento.png')); plt.close(fig)

    # 2. métricas en barras (small multiples, misma escala dentro de cada panel)
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.6))
    specs = [('rms', 100, 'RMS del error horizontal [cm]'),
             ('dentro_20', 1, 'Tiempo con error < 20 cm [%]'),
             ('e_cont', 100, 'Error horizontal al contacto [cm]')]
    for a, (k, s, ttl) in zip(axs, specs):
        vals = np.array([r[k] * s for r in R])
        a.bar(x, np.nan_to_num(vals), width=0.6, color=C_DRON)
        for xi, vv in zip(x, vals):
            a.text(xi, (0 if np.isnan(vv) else vv), 'sin contacto\nen plataforma' if np.isnan(vv) else f'{vv:.0f}',
                   ha='center', va='bottom', fontsize=10, color=TXT2 if np.isnan(vv) else TXT)
        a.set_xticks(x, [f'V{i+1}' for i in range(n)]); a.set_title(ttl, fontsize=11.5)
        a.grid(axis='x', visible=False); a.margins(y=0.15)
    fig.suptitle('Resumen de desempeño por vuelo', x=0.07, ha='left', fontsize=14, fontweight='bold')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'comparativa_metricas.png')); plt.close(fig)

    # 3. oleaje de la plataforma
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 4.8), gridspec_kw=dict(width_ratios=[2, 1]))
    v, r = V[3], R[3]  # vuelo con más datos de la base
    tb, zb = v['raw']['tb'], v['raw']['Pb'][:, 2]
    m = (tb > r['t_conv']) & (tb < r['t_conv'] + 40)
    a1.plot(tb[m], zb[m] * 100, '.', ms=1.5, color=C_BASE)
    a1.set_xlabel('tiempo [s]'); a1.set_ylabel('altura de la plataforma [cm]')
    a1.set_title(f'Movimiento vertical de la plataforma — {etiqueta(3, v)}, 40 s')
    bins = np.linspace(-40, 40, 41)
    todo = np.concatenate([rr['vz_ola'] for rr in R]) * 100
    todo = todo[np.abs(todo) > 1]  # solo cuando la plataforma se mueve
    a2.hist(todo, bins=bins, color=C_BASE, edgecolor='white', linewidth=1)
    p95 = np.percentile(np.abs(todo), 95)
    for sgn in (-1, 1):
        a2.axvline(sgn * p95, color=TXT2, lw=1.2, ls=(0, (4, 3)))
    a2.text(p95 + 1.5, a2.get_ylim()[1] * 0.85, f'P95 |vz|\n{p95:.0f} cm/s', color=TXT, fontsize=10)
    a2.set_xlabel('velocidad vertical de la plataforma [cm/s]'); a2.set_ylabel('muestras')
    a2.set_title('Velocidad del oleaje (5 vuelos, plataforma en movimiento)')
    a2.grid(axis='x', visible=False)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'oleaje_plataforma.png')); plt.close(fig)

    # 4. trayectorias de todos los vuelos (vista superior, relativa a la plataforma)
    fig, axs = plt.subplots(1, n, figsize=(3.4 * n, 3.9), sharex=True, sharey=True)
    for k, (a, rr) in enumerate(zip(axs, R)):
        s = rr['seg']
        a.add_patch(plt.Circle((0, 0), 20, fill=False, ec=C_BASE, lw=1.5, ls=(0, (4, 3))))
        a.plot(rr['ex'][s] * 100, rr['ey'][s] * 100, color=C_DRON, lw=0.7)
        a.plot(0, 0, '+', color=C_BASE, ms=12, mew=2)
        if rr['i_cont'] is not None:
            a.plot(rr['ex'][rr['i_cont']] * 100, rr['ey'][rr['i_cont']] * 100, 'o', color=C_REL, ms=9, mec='white', mew=1.5)
        a.set_title(labs[k], fontsize=11); a.set_aspect('equal'); a.set_xlabel('x rel [cm]')
    axs[0].set_ylabel('y rel [cm]'); axs[0].set_xlim(-100, 100); axs[0].set_ylim(-100, 100)
    fig.suptitle('Posición del dron respecto al centro de la plataforma (fase de seguimiento)  ·  círculo = 20 cm  ·  punto verde = contacto',
                 x=0.03, ha='left', fontsize=12.5, fontweight='bold')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'comparativa_posicion_relativa.png')); plt.close(fig)

    # 5. altura relativa alineada al contacto
    fig, ax = plt.subplots(figsize=(10, 5))
    for k, (v, rr) in enumerate(zip(V, R)):
        if rr['i_cont'] is None:
            continue
        tt = v['t'] - rr['t_cont']; m = (tt > -15) & (tt < 0.6)
        ax.plot(tt[m], rr['h'][m], lw=1.6, color=['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4'][k], label=labs[k])
    ax.axhline(H_PATAS, color=TXT2, lw=1, ls=(0, (4, 3)))
    ax.set_xlabel('tiempo respecto al contacto [s]'); ax.set_ylabel('altura relativa dron − plataforma [m]')
    ax.set_title('Descenso final: altura relativa alineada al instante de contacto'); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(out, 'comparativa_descenso.png')); plt.close(fig)

def main():
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    V = [cargar(f) for f in archivos(src)]
    R = [analizar(v) for v in V]
    for i, (v, r) in enumerate(zip(V, R)):
        fig_vuelo(i, v, r, out); fig_descenso(i, v, r, out)
    fig_comparativas(V, R, out)
    campos = [('Vuelo', None), ('Bag', None), ('Duración en aire [s]', 'dur'), ('Altura máx. dron [m]', 'z_max'),
              ('Tiempo en seguimiento [s]', 't_seg'), ('Altura relativa mediana [m]', 'h_med'),
              ('Error RMS [cm]', 'rms'), ('Error medio [cm]', 'media'), ('Error P95 [cm]', 'p95'),
              ('Tiempo con error <20 cm [%]', 'dentro_20'), ('Error al contacto [cm]', 'e_cont'), ('Dist. a plataforma al quedar en piso [cm]', 'd_piso'),
              ('Oleaje amplitud [cm]', 'base_amp'), ('Oleaje vel. vertical P95 [cm/s]', 'vz_p95'),
              ('Datos válidos dron [%]', None), ('Datos válidos plataforma [%]', None)]
    cm = {'rms', 'media', 'p95', 'e_cont', 'base_amp', 'vz_p95', 'd_piso'}
    filas = []
    for i, (v, r) in enumerate(zip(V, R)):
        f = [f'V{i+1}', v['nombre']]
        for nom, k in campos[2:-2]:
            val = r[k] * (100 if k in cm else 1)
            f.append('—' if np.isnan(val) else (f'{val:.2f}' if k in ('h_med', 'z_max') else f'{val:.0f}' if abs(val) >= 10 else f'{val:.1f}'))
        f += [f'{v["valid_dron"]*100:.0f}', f'{v["valid_base"]*100:.0f}']
        filas.append(f)
    with open(os.path.join(out, 'tabla_metricas.csv'), 'w', newline='') as fh:
        w = csv.writer(fh); w.writerow([c[0] for c in campos]); w.writerows(filas)
    for fila in filas:
        print(' | '.join(fila))

if __name__ == '__main__':
    main()
