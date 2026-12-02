"""Metricas por vuelo (dron_real --tiempo-real) del 24 nov (137-147): toque fisico vs contacto declarado."""
import csv, glob, os, sys, math
D = sys.argv[1] if len(sys.argv) > 1 else '.'
SES = {}  # t_mono rangos por sesion
mapa = {'124048':140,'124119':140,'124125':141,'124108':142,'124252':142,'124413':142,'124618':142,'124634':143,'124837':143}
fl = lambda x: float(x) if x not in ('', 'nan') else math.nan
print(f"{'csv':7} ses {'fase_fin':10} {'dur':>5} {'hmin':>5} {'vU_toque':>8} {'vpad':>6} {'vrel':>6} {'t_toque':>7} {'t_decl':>6} {'retraso':>7} {'exy_t':>6} {'vU_min_desc':>11} {'n_ID1':>5} {'n_ID2':>5} {'n_anillo':>8} {'saltos>4cm':>10}")
for f in sorted(glob.glob(os.path.join(D, 'aterrizaje_*.csv'))):
    k = os.path.basename(f)[20:26]
    r = list(csv.DictReader(open(f)))
    if len(r) < 30: 
        print(f"{k} {mapa.get(k,0)} corto ({len(r)} filas)"); continue
    t = [fl(x['t']) for x in r]; t0 = t[0]
    vU = [fl(x['vU']) for x in r]; pv = [fl(x['plat_vU']) for x in r]
    he = [fl(x['h_est']) for x in r]; fase = [x['fase'] for x in r]
    hc = [fl(x['h_cam']) for x in r]; ids = [x['id'] for x in r]; exy=[fl(x['e_xy']) for x in r]
    # toque: en compromiso, primer instante donde vU sube de < -0.12 a > -0.04 y se queda 0.3 s
    it = None
    ic = next((i for i, x in enumerate(fase) if x == 'compromiso'), None)
    if ic is not None:
        # toque: desde ahi la vU del EKF se queda en |vU| < 0.08 hasta el final (posado)
        i = len(r)
        while i > ic and abs(vU[i-1]) < 0.08: i -= 1
        it = i if i < len(r) - 3 else len(r) - 1
    # cuadros con h_cam nueva (cambia)
    nueva = [i for i in range(1, len(r)) if hc[i] == hc[i] and hc[i] != hc[i-1]]
    ult_det = t[nueva[-1]] - t0 if nueva else math.nan
    saltos = sum(1 for a, b in zip(nueva, nueva[1:]) if ids[a] != ids[b] and abs(hc[b]-hc[a]) > 0.04)
    nid = lambda s: sum(1 for i in nueva if ids[i] in s)
    an = {str(i) for i in range(10, 18)}
    desc = [vU[i] for i in range(len(r)) if fase[i] in ('descenso','compromiso') and (it is None or i < it)]
    if it:
        j0 = max(0, it - 15)
        jm = min(range(j0, it), key=lambda j: vU[j])
        vt, vp = vU[jm], pv[jm]
        tt = t[it] - t0
        s = f"{vt:8.2f} {vp:6.2f} {vt-vp:6.2f} {tt:7.2f} {t[-1]-t0:6.2f} {t[-1]-t[it]:7.2f} {exy[it]*100:5.1f}c"
    else:
        s = f"{'-':>8} {'-':>6} {'-':>6} {'-':>7} {t[-1]-t0:6.2f} {'-':>7} {'-':>6}"
    print(f"{k} {mapa.get(k,0)} {fase[-1]:10} {t[-1]-t0:5.1f} {min(he):5.2f} {s} {min(desc) if desc else math.nan:11.2f} {nid({'1'}):5} {nid({'2'}):5} {nid(an):8} {saltos:10}  ult_det {ult_det:5.2f}")
