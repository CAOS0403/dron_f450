#!/bin/bash
# Copia el código y la calibración que viven en el Pi a pi_respaldo/ para versionarlos en git.
# Uso: bash ~/dron_f450/traer_codigo_pi.sh [pi|pi-wifi]   (luego: git add pi_respaldo && git commit && git push)
PI=${1:-pi}
cd "$(dirname "$0")" || exit 1
ssh -o ConnectTimeout=8 $PI true 2>/dev/null || { echo "No llego al Pi ($PI). Conecta el cable (pi) o el Wi-Fi del Pi (pi-wifi) y reintenta."; exit 1; }
mkdir -p pi_respaldo
FALLAS=""
for d in aruco mav grabador_vuelo dron_f450_sim datos_alberto calib_20261110 dron_real; do
  echo "== $d"
  ok=0
  for intento in 1 2 3; do
    rsync -a --timeout=30 -e "ssh -o ConnectTimeout=8" --exclude '__pycache__' --exclude 'logs/' --exclude '*.mp4' --exclude '*.h264' \
      "$PI:$d/" "pi_respaldo/$d/" 2>/dev/null && { ok=1; break; }
    echo "   intento $intento falló, reintento en 5 s..."; sleep 5
  done
  [ $ok = 1 ] || FALLAS="$FALLAS $d"
done
du -sh pi_respaldo
[ -z "$FALLAS" ] && echo "Listo: todo copiado." || echo "FALTARON:$FALLAS  -> vuelve a correr el script (solo copia lo que falta)."
