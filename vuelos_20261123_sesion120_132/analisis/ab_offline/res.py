import csv,glob,numpy as np,sys
B='/home/fcoal/dron_450/dron_f450/simulacion/logs_offline/ajuste_vertical/'
for n in sys.argv[1:]:
  for d in sorted(glob.glob(B+n+'/*/resumen.csv')):
    r=list(csv.DictReader(open(d)))
    f=lambda k:np.array([float(x[k]) if x.get(k) not in ('',None,'nan') else np.nan for x in r])
    ok=[x['resultado']=='aterrizo' for x in r]; vr=np.abs(f('v_rel_real')); ex=f('e_xy_real'); t=f('t_aterrizaje'); ab=f('abortos'); rh=f('rms_h')
    exi=sum(1 for o,v,e in zip(ok,vr,ex) if o and v<=0.35 and e<=0.10)
    res={}
    for x in r: res[x['resultado']]=res.get(x['resultado'],0)+1
    print(f"| {n} | {d.split('/')[-2]} | {len(r)} | {sum(ok)} | {exi} | {np.nanmedian(t):.1f} | {np.nansum(ab):.0f} | {np.nanmedian(vr):.2f} / {np.nanmax(vr):.2f} | {np.nanmedian(ex)*100:.1f} | {np.nanmean(rh)*100:.1f} | {res} |")
