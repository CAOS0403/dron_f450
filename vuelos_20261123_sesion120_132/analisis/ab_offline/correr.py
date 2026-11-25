import subprocess, sys, os, concurrent.futures as cf, csv, math, statistics as st
RAIZ='/home/fcoal/dron_450/dron_f450/simulacion'
MUNDO=["--anillo","--sensores-f450","--retraso-f450","--actitud-f450","--perturbacion-f450","--vibracion","0.6"]
VERT={'viejo':["--kv-z","2.0","--tau-z","0.17"],
      'f450':["--kv-z","3.3","--tau-z","0.05","--retardo-z-extra","0.2"],
      'r1':["--kv-z","3.3","--tau-z","0.05"],
      'r1cam':["--kv-z","3.3","--tau-z","0.05","--escala-vz","1.12","--retardo-cam-extra","0.08"],
      'resc':["--kv-z","3.3","--tau-z","0.05","--escala-vz","1.12"],
      'r2cam':["--kv-z","2.5","--tau-z","0.08","--retardo-z-extra","0.05","--escala-vz","1.12","--retardo-cam-extra","0.08"]}
SCRIPT=["--modelo","f450","--salida","actitud","--fuente-z","vz","--perdida-f450","--sync","--sync-modo","tiempo_real"]
COND={"lab":lambda k:["--freq","0.126","--amp","0.06"],
      "irreg":lambda k:["--perfil","aleatorio","--freq","0.08","--freq2","0.35","--n-comp","6","--amp","0.10","--semilla",str(100+k)]}
VIEJO=["--rt-k-ff-vel","1","--rt-v-ff-max","0","--rt-kpos-z","0","--rt-v-bajada-max","0","--rt-retardo-z","0.3","--rt-tau-z","0.5"]
def run(job):
    nombre,cond,vert,extra,k=job
    d=f"{RAIZ}/logs_offline/ajuste_vertical/{nombre}/{cond}"
    os.makedirs(d,exist_ok=True)
    cmd=[sys.executable,f"{RAIZ}/tools/prueba_offline.py",*COND[cond](k),*MUNDO,*VERT[vert],"--semilla-base",str(7919*k),"--"]+SCRIPT+extra+["--etiqueta",nombre,"--logdir",d]
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=900)
    return nombre,cond,k,(r.stdout.strip().splitlines() or [r.stderr[-300:]])[-1]
if __name__=='__main__':
    # uso: correr.py nombre vert n conds... -- extra
    a=sys.argv[1:]; extra=[]
    if '--' in a: i=a.index('--'); extra=a[i+1:]; a=a[:i]
    nombre,vert,n=a[0],a[1],int(a[2]); conds=a[3:]
    if extra==['VIEJO']: extra=VIEJO
    jobs=[(nombre,c,vert,extra,k) for c in conds for k in range(n)]
    with cf.ProcessPoolExecutor(int(os.environ.get('PAR','6'))) as ex:
        for res in ex.map(run,jobs): print(*res,flush=True)
