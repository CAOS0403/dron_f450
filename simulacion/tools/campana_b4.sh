#!/usr/bin/env bash
# Campana final B4 (17 nov 2026). Reanudable: por condicion corre solo los aterrizajes que faltan
# (filas de logs/B4/<condicion>/resumen.csv; los intentos que no llegan a correr no dejan fila).
#   principal:  Z senoidal + zigzag a 0.1 / 0.2 / 0.3 Hz, 20 por frecuencia
#   referencia: Z sola, 10 por frecuencia
#   diagnostico (NO cuenta): Z + zigzag SIN --perturbacion-f450, 10 por frecuencia
# Todo con lo medido en el F450 (tools/campana_gazebo.py) y sin la frecuencia en el control.
cd "$(dirname "$0")/.."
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
    /usr/bin/python3 tools/campana_gazebo.py --nombre "$d" --corridas "$k" "$@"
  done
}
for f in 0.1 0.2 0.3; do corre B4/zz_$f 20 --freq $f --xy zigzag; done
for f in 0.1 0.2 0.3; do corre B4/z_$f 10 --freq $f; done
for f in 0.1 0.2 0.3; do corre B4_diag_sin_perturbacion/zz_$f 10 --freq $f --xy zigzag --sin-perturbacion; done
echo "[$(date +%H:%M:%S)] campana B4 terminada"
