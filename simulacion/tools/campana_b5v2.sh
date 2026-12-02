#!/usr/bin/env bash
# Campana B5v2 (25 nov 2026, pedida por Alberto): el brazo m1 (--rt-t-prev 0.5, experimental) en las condiciones
# principal y original de B5, con las MISMAS semillas que B5, para que cada intento quede pareado con el suyo de
# B5 (el codigo que volo). "Como en vuelo" con m1 ya se corrio en B5 (logs/B5/azar15_zz_m1) y no se repite.
# Todo lo demas como en tools/campana_b5.sh: control del F450 (capa de tiempo real + anillo), realismo B5, todas las
# perturbaciones, --fuente-z vz y SIN la frecuencia en el control. Reanudable: por condicion corre solo los
# aterrizajes que faltan (filas de logs/B5v2/<condicion>/resumen.csv).
#   zz_<f>_m1:          seno de 25 cm + zigzag a 0.1 / 0.2 / 0.3 Hz, 20 por frecuencia (semillas 3100/3200/3300)
#   orig_0.126_zz_m1:   0.126 Hz, +-5 cm + zigzag, 10 (semilla 6000)
cd "$(dirname "$0")/.."
M1="--tiempo-real --rt-t-prev 0.5"
faltan() {  # carpeta, objetivo
  local n=0
  [ -f "logs/$1/resumen.csv" ] && n=$(( $(wc -l < "logs/$1/resumen.csv") - 1 ))
  echo $(( $2 > n ? $2 - n : 0 ))
}
corre() {  # carpeta, objetivo, opciones de campana_gazebo
  local d=$1 obj=$2; shift 2
  local k
  for intento in 1 2 3; do            # si un intento no corre (p. ej. no se pudo centrar), se repite
    k=$(faltan "$d" "$obj")
    [ "$k" -le 0 ] && return
    echo "[$(date +%H:%M:%S)] $d: faltan $k"
    /usr/bin/python3 tools/campana_gazebo.py --nombre "$d" --corridas "$k" --sesion b5v2 "$@"
  done
}
for f in 0.1 0.2 0.3; do
  s=$(python3 -c "print(int(3000 + 1000 * $f))")      # = semillas de B5/zz_$f
  corre B5v2/zz_${f}_m1 20 --freq $f --xy zigzag --semilla-base $s -- $M1
done
corre B5v2/orig_0.126_zz_m1 10 --freq 0.126 --amp 0.05 --xy zigzag --semilla-base 6000 -- $M1
echo "[$(date +%H:%M:%S)] campana B5v2 terminada"
