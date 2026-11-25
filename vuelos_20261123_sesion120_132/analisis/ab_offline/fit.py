import csv, numpy as np, sys, glob
for f in sys.argv[1:]:
    r=list(csv.DictReader(open(f)))
    g=lambda k: np.array([float(x[k]) if x.get(k) not in ('','nan',None) else np.nan for x in r])
    t=g('t');vU=g('vU');vc=g('vcU');pv=g('plat_vU');gpv=g('gt_plat_vU')
    dt=np.median(np.diff(t)); best=None
    for d in range(0,30):
        for tau in np.arange(0.05,1.01,0.05):
            v=vU[0]; sim=[]
            for i in range(len(t)):
                u=vc[i-d] if i-d>=0 and np.isfinite(vc[i-d]) else v
                v+=(u-v)*min(1,dt/tau); sim.append(v)
                if i%25==0: v=vU[i]
            e=np.nanmean((np.array(sim)-vU)**2)
            if best is None or e<best[0]: best=(e,d*dt,tau)
    m=np.isfinite(pv)&np.isfinite(gpv)
    print(f.split('/')[-1],'retardo %.2f tau %.2f'%(best[1],best[2]),' std plat_vU est %.3f real %.3f err %.3f'%(np.nanstd(pv),np.nanstd(gpv[m]),np.nanstd(pv[m]-gpv[m])), 'std vU %.3f'%np.nanstd(vU))
