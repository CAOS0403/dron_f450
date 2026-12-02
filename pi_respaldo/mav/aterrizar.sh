#!/bin/bash
# Atajo para aterrizar.py (aterrizaje sobre el pad).  Uso:
#   ~/mav/aterrizar.sh start [V]     arranca en modo vuelo (bajada V m/s, default 0.35) dentro de tmux "hover"
#   ~/mav/aterrizar.sh seco          arranca la prueba en seco (no manda nada)
#   ~/mav/aterrizar.sh osc           ATERRIZA sobre la plataforma que oscila en Z (sigue al pad en X-Y y Z)
#   ~/mav/aterrizar.sh osc-seco      lo mismo en seco (estima la oscilacion, no manda nada)
#   ~/mav/aterrizar.sh registrar     vuelo de datos sobre la plataforma que oscila (hover + escalones, NO aterriza)
#   ~/mav/aterrizar.sh registrar-seco  lo mismo en seco (solo registra lo que ve la camara)
#   ~/mav/aterrizar.sh ver           muestra el estado en vivo (salir con Ctrl+C, el script sigue)
#   ~/mav/aterrizar.sh stop          detiene el script y vuelve a encender el video normal
#   ~/mav/aterrizar.sh estado        dice si esta corriendo y la ultima linea
cd ~/mav || exit 1
LOG=/tmp/aterrizar_vuelo.log
case "$1" in
  start)
    V=${2:-0.35}
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py --fly --v-bajada $V 2>&1 | tee $LOG"
    sleep 8
    echo "Arrancado (bajada $V m/s). Ultima linea:"
    grep -a -E "esperando|MANDANDO|ABORT|LAND|Traceback" $LOG | tail -1 | cut -c1-160
    ;;
  seco)
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py 2>&1 | tee $LOG"
    sleep 8; grep -a PRUEBA $LOG | tail -1 | cut -c1-160
    ;;
  osc)
    # aterrizaje sobre la plataforma que oscila en Z (aterrizaje_osc_logic.py, layout de ArUcos del 2026-11-19)
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py --fly --modo osc 2>&1 | tee $LOG"
    sleep 8
    echo "Arrancado en modo OSC (aterriza con la plataforma oscilando). Ultima linea:"
    grep -a -E "layout|esperando|MANDANDO|ABORT|LAND|Traceback|OJO" $LOG | tail -2 | cut -c1-200
    ;;
  osc-seco)
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py --modo osc 2>&1 | tee $LOG"
    sleep 8; grep -a -E "layout|PRUEBA|OJO|Traceback" $LOG | tail -2 | cut -c1-200
    ;;
  registrar)
    # vuelo de REGISTRO sobre la plataforma que oscila en altura: hover + escalones verticales, NO aterriza
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py --fly --modo registrar 2>&1 | tee $LOG"
    sleep 8
    echo "Arrancado en modo REGISTRO (no aterriza). Ultima linea:"
    grep -a -E "esperando|MANDANDO|ABORT|Traceback" $LOG | tail -1 | cut -c1-160
    ;;
  registrar-seco)
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux new -d -s hover "python3 aterrizar.py --modo registrar 2>&1 | tee $LOG"
    sleep 8; grep -a PRUEBA $LOG | tail -1 | cut -c1-160
    ;;
  ver)
    tail -f $LOG | grep --line-buffered -a -E "esperando|MANDANDO|ABORT|LAND|ATERRIZADO|\*\*\*|PRUEBA" | cut -c1-170
    ;;
  stop)
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"; sleep 3
    tmux kill-session -t hover 2>/dev/null
    systemctl --user start stream_vuelo
    echo "Detenido. Video normal: $(systemctl --user is-active stream_vuelo)"
    ;;
  estado)
    if pgrep -f "[p]ython3 aterrizar.py" >/dev/null; then echo "CORRIENDO"; else echo "NO corre"; fi
    grep -a -E "esperando|MANDANDO|ABORT|LAND|ATERRIZADO|PRUEBA" $LOG 2>/dev/null | tail -1 | cut -c1-160
    ;;
  *)
    sed -n 2,9p "$0"
    ;;
esac
