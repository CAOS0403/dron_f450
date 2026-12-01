#!/usr/bin/env bash
# Calibracion de --retardo-vz-extra para la campana B6 (1 dic 2026). Condicion de B6 (azar 0.2-0.5 Hz,
# 10 cm de carrera, zigzag, realismo B5 completo), brazo A (ventana completa), 6 intentos por valor con las
# mismas semillas de realismo (7900-7905). Analisis: tools/calibrar_vertical_b6.py. No cuenta para B6.
# Sesion de tmux b6sim (campana_gazebo.py mata la sesion con ese nombre al empezar).
cd "$(dirname "$0")/.."
AZAR10="--perfil azar --freq 0.2 --freq2 0.5 --amp 0.05 --semilla-plat 31 --xy zigzag"
for S in "$@"; do
  d=B6_calib/x$S
  for intento in 1 2 3; do
    n=0; [ -f "logs/$d/resumen.csv" ] && n=$(( $(wc -l < "logs/$d/resumen.csv") - 1 ))
    [ "$n" -ge 6 ] && break
    echo "[$(date +%H:%M:%S)] $d: faltan $((6 - n))"
    # semilla del intento k = 7900 + k (k = intentos ya en la carpeta)
    /usr/bin/python3 tools/campana_gazebo.py --nombre "$d" --corridas $((6 - n)) --sesion b6sim \
        $AZAR10 --semilla-base 7900 -- --sync-modo tiempo_real --retardo-vz-extra "$S"
  done
done
echo "[$(date +%H:%M:%S)] calibracion B6 terminada"
