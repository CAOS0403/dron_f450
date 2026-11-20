import csv,sys,numpy as np
def load(fn):
    r=list(csv.DictReader(open(fn)))
    def f(x):
        try: return float(x)
        except: return np.nan
    keys=[k for k in r[0].keys() if k not in ("mode","fase")]
    C={k:np.array([f(x[k]) for x in r]) for k in keys}
    C["mode"]=np.array([x["mode"] for x in r]); C["fase"]=np.array([x["fase"] for x in r])
    return C
def runs(C):
    idx=np.where(C["sending"]==1)[0]
    return np.split(idx,np.where(np.diff(idx)>5)[0]+1) if len(idx) else []
if __name__=="__main__":
    for fn in sys.argv[1:]:
        C=load(fn); t=C["t"]; print("==",fn,"filas",len(t),"dur",round(t[-1]-t[0]),"s")
        for n,ix in enumerate(runs(C),1):
            a,b=ix[0],ix[-1]; m=slice(a,b+1); det=~np.isnan(C["id"][m]); rad=np.hypot(C["e_fwd"][m],C["e_right"][m])
            fs=C["fase"][m]; seq=[fs[0]]
            for x in fs:
                if x!=seq[-1]: seq.append(x)
            dur={k:round(float(np.sum(fs==k))*(t[b]-t[a])/len(ix),1) for k in dict.fromkeys(fs)}
            fin=C["mode"][min(b+3,len(t)-1)]
            print(f"\n#{n} t {t[a]:.1f}-{t[b]:.1f} ({t[b]-t[a]:.1f}s) fin->{fin} Hz {len(ix)/(t[b]-t[a]):.0f} det {100*det.mean():.0f}% nm {np.nanmean(C['n_marc'][m]):.1f} bat {np.nanmean(C['bat_v'][m]):.2f}")
            print("   fases:"," > ".join(seq)); print("   duracion:",dur)
            print(f"   entrada alt {C['alt'][m][det][0]:.2f} rad {rad[det][0]:.2f} | radial media {np.nanmean(rad):.3f} p95 {np.nanpercentile(rad,95):.3f} | cmd max r {np.max(np.abs(C['roll_cmd'][m])):.1f} p {np.max(np.abs(C['pitch_cmd'][m])):.1f}")
            for ph in ("SEGUIR","FINAL","TOQUE","REENGANCHAR"):
                mm=np.zeros(len(t),bool); mm[a:b+1]=fs==ph
                if mm.any():
                    d2=~np.isnan(C["id"][mm])
                    if d2.any(): print(f"   {ph:11s} alt {np.nanmin(C['alt'][mm]):.2f}-{np.nanmax(C['alt'][mm]):.2f} vz media {np.nanmean(C['vz_up'][mm]):+.2f} min {np.nanmin(C['vz_up'][mm]):+.2f} | radial media {np.nanmean(np.hypot(C['e_fwd'][mm],C['e_right'][mm])):.3f} max {np.nanmax(np.hypot(C['e_fwd'][mm],C['e_right'][mm])):.3f} | vrel media {np.nanmean(C['vrel'][mm]):.2f} | det {100*d2.mean():.0f}% | thr {np.mean(C['thrust'][mm]):.3f}")
            # ultimos datos vistos
            lv=np.where(det)[0][-1]; i=a+lv
            print(f"   ultimo visto: alt {C['alt'][i]:.3f} vz {C['vz_up'][i]:+.2f} e ({C['e_fwd'][i]:+.3f},{C['e_right'][i]:+.3f}) {t[b]-t[i]:.2f}s antes del fin; fase fin {fs[-1]}")
            L=(C["mode"]=="LAND")&(t>t[b])&(t<t[b]+10)
            if L.any():
                la=L&(C["armed"]==1); print(f"   LAND->desarme {t[la][-1]-t[L][0]:.2f} s; inclinacion max en LAND r {np.nanmax(np.abs(C['roll'][la])):.1f} p {np.nanmax(np.abs(C['pitch'][la])):.1f}")
                # posado: marcador visto tras LAND
                pv=L&~np.isnan(C["id"])
                if pv.any(): print(f"   tras LAND se ve el pad {pv.sum()} cuadros: alt {np.nanmedian(C['alt'][pv]):.3f} e ({np.nanmedian(C['e_fwd'][pv]):+.3f},{np.nanmedian(C['e_right'][pv]):+.3f})")
