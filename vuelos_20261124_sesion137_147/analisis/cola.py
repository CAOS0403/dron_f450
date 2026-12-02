import csv,sys
for f in sys.argv[1:]:
    r=list(csv.DictReader(open(f))); t1=float(r[-1]['t'])
    print('==',f[-10:-4])
    last=-9
    for x in r:
        t=float(x['t'])-t1
        if t>-1.6 and (t-last>=0.1 or x is r[-1]):
            last=t; print(f"{t:6.2f} {x['fase'][:6]:6} h_est={float(x['h_est']):5.2f} h_cam={x['h_cam'][:5]:5} vU={float(x['vU']):5.2f} vcU={float(x['vcU']):5.2f} aU={float(x['aU']):5.2f} exy={float(x['e_xy'])*100:4.1f} pvU={float(x['plat_vU']):5.2f} th={x['thrust'][:4]}")
