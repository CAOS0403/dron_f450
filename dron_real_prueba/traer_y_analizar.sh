#!/bin/bash
# Despues de volar el control de la simulacion: trae los logs del Pi y corre el analisis del paquete.
#
#   bash ~/dron_f450/dron_real_prueba/traer_y_analizar.sh [pi|pi-wifi] [N] [opciones de analizar_vuelo.sh]
#
#   N = cuantas sesiones del grabador (las ultimas) traer para comparar con la Pixhawk (default 1; 0 = ninguna)
#   Por defecto analiza con la plataforma actual: --condicion z --freq-plataforma 0.126 (0.126 Hz, +-6 cm).
# Deja todo en dron_real_prueba/pc/logs_vuelo/<fecha>/ (logs_real/, grabador/sesion_NNN/, analisis/).
set -uo pipefail
PI=${1:-pi}; N=${2:-1}; shift $(( $# < 2 ? $# : 2 ))
AQUI="$(cd "$(dirname "$0")" && pwd)"
DEST="$AQUI/pc/logs_vuelo/$(date +%Y-%m-%d)"
mkdir -p "$DEST/logs_real"
ssh -o ConnectTimeout=10 $PI true || { echo "El Pi ($PI) no responde"; exit 1; }
rsync -a "$PI:dron_real/logs_real/" "$DEST/logs_real/" || exit 1
echo "logs_real: $(ls "$DEST/logs_real" | wc -l) archivos"
if [ "$N" -gt 0 ]; then
    for s in $(ssh $PI "ls -d ~/grabador_vuelo/datos/sesion_* 2>/dev/null | tail -$N"); do
        mkdir -p "$DEST/grabador"
        rsync -a "$PI:$s" "$DEST/grabador/" && echo "grabador: $(basename "$s")"
    done
fi
OPC=("$@"); [ ${#OPC[@]} -eq 0 ] && OPC=(--condicion z --freq-plataforma 0.126)
PYTHON=${PYTHON:-python3} bash "$AQUI/pc/analizar_vuelo.sh" "$DEST" "${OPC[@]}"
