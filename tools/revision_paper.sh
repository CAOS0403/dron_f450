#!/usr/bin/env bash
# Revision del paquete del paper (18 nov 2026). Reanudable (campana_gazebo.py --pareado salta los
# pares hechos). Todo con lo medido en el F450 y sin la frecuencia en el control.
#  1. ID 2 lejano con poco peso en Z: --px-ref-z 150 (defecto) contra 0, Z + zigzag, 3 pares/frec.
#  2. --r-xy-escala 1 contra 2, Z + zigzag a 0.2 y 0.3 Hz, 10 pares por frecuencia.
cd "$(dirname "$0")/.."
for rep in $(seq 1 15); do
  for f in 0.1 0.2 0.3; do
    /usr/bin/python3 tools/campana_gazebo.py --nombre rev/pxz_zz_$f --freq $f --xy zigzag --corridas 3 \
      --semilla-base 300 --pareado "pxz150=" "pxz0=--px-ref-z 0"
  done
  for f in 0.2 0.3; do
    /usr/bin/python3 tools/campana_gazebo.py --nombre rev/rxy_zz_$f --freq $f --xy zigzag --corridas 10 \
      --semilla-base 500 --pareado "rxy1=--r-xy-escala 1" "rxy2=--r-xy-escala 2"
  done
done
echo "[$(date +%H:%M:%S)] revision terminada"
