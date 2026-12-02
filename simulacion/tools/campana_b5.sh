#!/usr/bin/env bash
# Campana B5 (25 nov 2026, matriz confirmada por Alberto). Reanudable: por condicion corre solo los
# aterrizajes que faltan (filas de logs/B5/<condicion>/resumen.csv); los intentos que no llegan a correr no
# dejan fila. Todo con el control que volo el F450 (scripts/aterrizaje_sim_f450.py: capa de tiempo real +
# detector con anillo), realismo B5 (scripts/realismo_b5.py), todas las perturbaciones del F450, --fuente-z vz
# y SIN la frecuencia en el control. Semillas fijas por condicion: el intento k usa --semilla-base + k.
#   principal:      Z senoidal de 25 cm + zigzag a 0.1 / 0.2 / 0.3 Hz, 20 por frecuencia
#   como en vuelo:  azar 0.2-0.5 Hz por ciclo, 15 cm + zigzag, 20
#   original:       0.126 Hz, +-5 cm + zigzag (plataforma de los vuelos 116/119), 10
#   brazo m1:       como en vuelo con --rt-t-prev 0.5 (experimental), 20, MISMAS semillas que "como en vuelo"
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
    /usr/bin/python3 tools/campana_gazebo.py --nombre "$d" --corridas "$k" --sesion b5 "$@"
  done
}
AZAR="--perfil azar --freq 0.2 --freq2 0.5 --amp 0.075 --semilla-plat 31 --xy zigzag"
for f in 0.1 0.2 0.3; do
  s=$(python3 -c "print(int(3000 + 1000 * $f))")
  corre B5/zz_$f 20 --freq $f --xy zigzag --semilla-base $s -- --tiempo-real
done
corre B5/azar15_zz 20 $AZAR --semilla-base 5000 -- --tiempo-real
corre B5/orig_0.126_zz 10 --freq 0.126 --amp 0.05 --xy zigzag --semilla-base 6000 -- --tiempo-real
corre B5/azar15_zz_m1 20 $AZAR --semilla-base 5000 -- --tiempo-real --rt-t-prev 0.5
echo "[$(date +%H:%M:%S)] campana B5 terminada"
