#!/bin/bash
# Copia el código y la calibración que viven en el Pi a pi_respaldo/ para versionarlos en git.
# Uso: bash ~/dron_f450/traer_codigo_pi.sh [pi|pi-wifi]   (luego: git add pi_respaldo && git commit && git push)
PI=${1:-pi}
cd "$(dirname "$0")" || exit 1
ssh -o ConnectTimeout=8 $PI true 2>/dev/null || { echo "No llego al Pi ($PI). Conecta el cable (pi) o el Wi-Fi del Pi (pi-wifi) y reintenta."; exit 1; }
mkdir -p pi_respaldo
for d in aruco mav grabador_vuelo dron_f450_sim datos_alberto calib_20261110 dron_real; do
  echo "== $d"
  rsync -a --exclude '__pycache__' --exclude 'logs/' --exclude '*.mp4' --exclude '*.h264' "$PI:$d/" "pi_respaldo/$d/" || echo "   (no existe o falló)"
done
du -sh pi_respaldo
