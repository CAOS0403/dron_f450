import csv, glob, os, sys
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D = sys.argv[1]
fs = [f for f in sorted(glob.glob(os.path.join(D, 'dron_real/aterrizaje_*.csv'))) if sum(1 for _ in open(f)) > 300]
fig, ax = plt.subplots(len(fs), 1, figsize=(11, 1.9 * len(fs)), sharex=False)
for a, f in zip(ax, fs):
    r = list(csv.DictReader(open(f)))
    t1 = float(r[-1]['t']); r = [x for x in r if float(x['t']) > t1 - 6]
    t = [float(x['t']) - t1 for x in r]
    g = lambda k: [float(x[k]) for x in r]
    a.plot(t, g('h_est'), label='h_est'); a.plot(t, g('h_ref'), '--', label='h_ref')
    a.plot(t, g('vU'), label='vU dron'); a.plot(t, g('vcU'), ':', label='vcU mandada')
    a.axhline(-0.35, color='r', lw=0.6); a.axhline(0, color='k', lw=0.4)
    a.set_ylim(-1, 1); a.set_ylabel(os.path.basename(f)[20:26], fontsize=8); a.tick_params(labelsize=7)
ax[0].legend(fontsize=7, ncol=4, loc='upper left'); ax[-1].set_xlabel('s antes del contacto declarado')
fig.tight_layout(); fig.savefig(os.path.join(D, 'analisis/ultimos_6s.png'), dpi=90)
