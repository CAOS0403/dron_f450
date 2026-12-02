#!/usr/bin/env bash
# Copia los logs del vuelo de la Raspberry Pi a la PC (Linux, WSL o macOS; necesita ssh y rsync).
#
#   ./copiar_logs.sh pi@<ip-de-la-pi> [carpeta del grabador en la Pi]
#
# Copia ~/dron_real/logs_real/ (aterrizaje_*.csv, consola_*.txt, resumen.csv) a
# ./logs_vuelo/<fecha>/logs_real/ y, si se da, la carpeta de sesiones del grabador de Carlos
# (sesion_NNN/, para tools/analizar_vuelo_f450.py) a ./logs_vuelo/<fecha>/grabador/.
# rsync solo trae lo nuevo: se puede repetir despues de cada vuelo.
# Desde Windows sin WSL (PowerShell, OpenSSH viene con Windows 10/11):
#   scp -r pi@<ip>:dron_real/logs_real .\logs_vuelo\<fecha>\
set -euo pipefail
if [ $# -lt 1 ]; then
    sed -n '2,13p' "$0"; exit 1
fi
PI="$1"
GRABADOR="${2:-}"
REMOTO="${REMOTO:-dron_real/logs_real}"          # relativo al home del usuario de la Pi
DEST="${DEST:-$(pwd)/logs_vuelo/$(date +%Y-%m-%d)}"
mkdir -p "$DEST/logs_real"
rsync -av --progress "$PI:$REMOTO/" "$DEST/logs_real/"
if [ -n "$GRABADOR" ]; then
    mkdir -p "$DEST/grabador"
    rsync -av --progress "$PI:$GRABADOR/" "$DEST/grabador/"
fi
echo
echo "Logs en $DEST"
echo "Analizar:  $(dirname "$0")/analizar_vuelo.sh $DEST [--condicion z|zz] [--freq-plataforma F]"
