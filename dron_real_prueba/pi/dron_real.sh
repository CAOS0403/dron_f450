#!/bin/bash
# Atajo para el control de la SIMULACION (aterrizaje_pd_ff.py) en el F450.  Es otro control,
# aparte de ~/mav/aterrizar.py: usa la misma camara y el mismo puerto MAVLink (14551), asi que
# este script detiene aterrizar.py / hover_1m.py y el video (stream_vuelo) antes de arrancar,
# y devuelve el video al terminar.  Uso (en el Pi):
#   ~/dron_real/dron_real.sh seco [opciones]          OBSERVA: vision + estimador + log, no manda nada
#   ~/dron_real/dron_real.sh volar [opciones]         VUELA: manda comandos mientras este en GUIDED_NOGPS
#     (desde el 23 nov ambos usan el anillo 10-17 por defecto; seco-anillo / volar-anillo = lo mismo)
#   ~/dron_real/dron_real.sh seco-sin-anillo | volar-sin-anillo [opciones]   solo IDs 1 y 2
#   ~/dron_real/dron_real.sh seco-rt | volar-rt [opciones]   modo TIEMPO REAL (23 nov): sin periodo ni
#     fase, ventana de contacto evaluada en cada ciclo (= seco/volar + --tiempo-real)
#   ~/dron_real/dron_real.sh camara [segundos] [--anillo]  prueba de camara (deteccion, latencia, enlace)
#   ~/dron_real/dron_real.sh ver                      salida en vivo (Ctrl+C sale, el control sigue)
#   ~/dron_real/dron_real.sh stop                     detiene el control (Ctrl+C) y enciende el video
#   ~/dron_real/dron_real.sh estado                   dice si corre y la ultima linea
# [opciones] pasan tal cual a real/aterrizaje_f450.py (p. ej. --etiqueta "osc 0.126" --wn-xy 0.9).
# Mientras corre cualquiera de estos, el video sigue en http://10.42.0.1:8000 (lo sirve el script).
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR" || exit 1
LOG=/tmp/dron_real_vuelo.log
SES=dron_real
PY="$DIR/.venv/bin/python"
[ -x "$PY" ] || PY=python3          # sin venv: Python del sistema (OpenCV 4.10 de apt)

parar_otros() {
    # otros controles que usan la 14551 o la camara
    pkill -INT -f "[p]ython3 (hover_1m|aterrizar).py"
    pkill -INT -f "[a]terrizaje_(f450|real).py|[p]rueba_camara(_f450)?.py"
    sleep 2
    tmux kill-session -t hover 2>/dev/null
    tmux kill-session -t $SES 2>/dev/null
    if systemctl --user is-active --quiet stream_vuelo; then
        systemctl --user stop stream_vuelo; sleep 1
    fi
}

arrancar() {     # $1 = texto, resto = argumentos de aterrizaje_f450.py
    local txt="$1"; shift
    parar_otros
    local args=""
    for a in "$@"; do args+=" $(printf '%q' "$a")"; done
    tmux new -d -s $SES "cd $DIR && $PY -u real/aterrizaje_f450.py$args 2>&1 | tee $LOG; systemctl --user start stream_vuelo"
    sleep 10
    echo "$txt  (tmux: $SES, log: $LOG)"
    grep -a -E "DETECTOR|MODO|Traceback|Error|ERROR|AVISO|layout" $LOG | tail -6 | cut -c1-200
}

case "$1" in
  seco|seco-anillo)   shift; arrancar "OBSERVANDO con anillo (no manda nada)" "$@" ;;
  seco-sin-anillo)    shift; arrancar "OBSERVANDO SIN anillo, solo IDs 1 y 2 (no manda nada)" --sin-anillo "$@" ;;
  volar|volar-anillo) shift; arrancar "VOLAR con anillo: activa con GUIDED_NOGPS (CH5 a la derecha), gas al centro" --volar "$@" ;;
  volar-sin-anillo)   shift; arrancar "VOLAR SIN anillo (IDs 1 y 2): activa con GUIDED_NOGPS (CH5 a la derecha), gas al centro" --volar --sin-anillo "$@" ;;
  seco-rt)            shift; arrancar "OBSERVANDO en modo TIEMPO REAL (no manda nada)" --tiempo-real "$@" ;;
  volar-rt)           shift; arrancar "VOLAR en modo TIEMPO REAL: activa con GUIDED_NOGPS (CH5 a la derecha), gas al centro" --volar --tiempo-real "$@" ;;
  camara)
    parar_otros
    $PY real/prueba_camara_f450.py --segundos "${2:-30}" --mav udpin:127.0.0.1:14552 "${@:3}"
    systemctl --user start stream_vuelo
    ;;
  ver)
    tail -f $LOG | cut -c1-200
    ;;
  stop)
    pkill -INT -f "[a]terrizaje_(f450|real).py"; sleep 4
    tmux kill-session -t $SES 2>/dev/null
    systemctl --user start stream_vuelo
    echo "Detenido. Video normal: $(systemctl --user is-active stream_vuelo)"
    ;;
  estado)
    if pgrep -f "[a]terrizaje_f450.py" >/dev/null; then echo "CORRIENDO"; else echo "NO corre"; fi
    tail -2 $LOG 2>/dev/null | cut -c1-200
    ;;
  *)
    sed -n 2,17p "$0"
    ;;
esac
