#!/usr/bin/env bash
# Prueba de la opcion (c) (--rt-a-pad-fase 0) en Gazebo, pedida por Alberto (25 nov 2026): 10 intentos en "como en
# vuelo" y 10 en seno de 0.3 Hz, con las semillas de los primeros 10 intentos de B5 (pares con el codigo que volo).
# Todo lo demas como en tools/campana_b5.sh. Reanudable.
cd "$(dirname "$0")/.."
C="--tiempo-real --rt-a-pad-fase 0"
faltan() { local n=0; [ -f "logs/$1/resumen.csv" ] && n=$(( $(wc -l < "logs/$1/resumen.csv") - 1 )); echo $(( $2 > n ? $2 - n : 0 )); }
corre() {
  local d=$1 obj=$2; shift 2
  local k
  for intento in 1 2 3; do
    k=$(faltan "$d" "$obj"); [ "$k" -le 0 ] && return
    echo "[$(date +%H:%M:%S)] $d: faltan $k"
    /usr/bin/python3 tools/campana_gazebo.py --nombre "$d" --corridas "$k" --sesion b5c "$@"
  done
}
corre B5c/azar15_zz_c 10 --perfil azar --freq 0.2 --freq2 0.5 --amp 0.075 --semilla-plat 31 --xy zigzag --semilla-base 5000 -- $C
corre B5c/zz_0.3_c 10 --freq 0.3 --xy zigzag --semilla-base 3300 -- $C
echo "[$(date +%H:%M:%S)] prueba de la opcion (c) terminada"
