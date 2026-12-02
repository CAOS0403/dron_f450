#!/bin/bash
# Atajo para hover_1m.py.  Uso:
#   ~/mav/hover.sh start [ALT]   arranca en modo vuelo (default ALT=1.2 m) dentro de tmux "hover"
#   ~/mav/hover.sh seco          arranca la prueba en seco (no manda nada)
#   ~/mav/hover.sh ver           muestra el estado en vivo (salir con Ctrl+C, el script sigue)
#   ~/mav/hover.sh stop          detiene el script y vuelve a encender el video normal
#   ~/mav/hover.sh estado        dice si esta corriendo y la ultima linea
cd ~/mav || exit 1
LOG=/tmp/hover_vuelo.log
case "$1" in
  start)
    ALT=${2:-1.2}
    pkill -INT -f "[p]ython3 hover_1m.py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 hover_1m.py --fly --alt $ALT --max-over 0.6 --kz 0.10 2>&1 | tee $LOG"
    sleep 8
    echo "Arrancado (alt objetivo $ALT m). Ultima linea:"
    grep -a -E "esperando|MANDANDO|ABORT|Traceback" $LOG | tail -1 | cut -c1-160
    ;;
  seco)
    pkill -INT -f "[p]ython3 hover_1m.py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 hover_1m.py 2>&1 | tee $LOG"
    sleep 8; grep -a PRUEBA $LOG | tail -1 | cut -c1-160
    ;;
  ver)
    tail -f $LOG | grep --line-buffered -a -E "esperando|MANDANDO|ABORT|\*\*\*|PRUEBA" | cut -c1-170
    ;;
  stop)
    pkill -INT -f "[p]ython3 hover_1m.py"; sleep 3
    tmux kill-session -t hover 2>/dev/null
    systemctl --user start stream_vuelo
    echo "Detenido. Video normal: $(systemctl --user is-active stream_vuelo)"
    ;;
  estado)
    if pgrep -f "[p]ython3 hover_1m.py" >/dev/null; then echo "CORRIENDO"; else echo "NO corre"; fi
    grep -a -E "esperando|MANDANDO|ABORT|PRUEBA" $LOG 2>/dev/null | tail -1 | cut -c1-160
    ;;
  *)
    sed -n 2,7p "$0"
    ;;
esac
