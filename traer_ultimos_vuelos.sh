#!/bin/bash
# Baja del Pi los ultimos vuelos del dron. Solo lee: no borra ni cambia nada en el Pi ni en la Pixhawk.
# No necesita internet: basta con estar conectado al Wi-Fi del Pi (o por cable).
#
#   bash ~/dron_f450/traer_ultimos_vuelos.sh [pi-wifi|pi] [N]          (default: pi-wifi 2)
#
# Trae a ~/dron_f450/vuelos_<fecha_hora>/:
#   grabador/   las N ultimas sesiones del grabador a 50 Hz (~/grabador_vuelo/datos/sesion_NNN)
#   mav/        los N ultimos CSV de aterrizar.py (~/mav/logs) y la consola /tmp/aterrizar_vuelo.log
#   dron_real/  los logs del control de la simulacion (~/dron_real/logs_real), si existen
#   bin/        los N ultimos .bin de la Pixhawk (via MAVLink, con logs_list.py) y la lista completa
#
# La sesion del grabador y el .bin mas nuevos suelen ser los de ESTE encendido (sin vuelo), asi que por
# default se saltan (SALTAR=1). Si los vuelos fueron en este mismo encendido: SALTAR=0 bash ...
# Para elegir los .bin a mano (los numeros salen en bin/lista_logs.txt):  BIN="41 42" bash ...
set -uo pipefail
PI=${1:-pi-wifi}; N=${2:-2}; SALTAR=${SALTAR:-1}
DEST=~/dron_f450/vuelos_$(date +%Y%m%d_%H%M)
mkdir -p "$DEST"/{grabador,mav,dron_real,bin}

ssh -o ConnectTimeout=10 $PI true || { echo "El Pi ($PI) no responde. ¿Estas en su Wi-Fi?"; exit 1; }
echo "Destino: $DEST"

echo "== Grabador (todas las sesiones, la ultima es la de este encendido):"
ssh $PI 'cd ~/grabador_vuelo/datos 2>/dev/null && for s in $(ls -d sesion_* | sort | tail -6); do echo "  $s  $(du -sh $s | cut -f1)  $(stat -c %y $s | cut -c1-16)"; done'
for s in $(ssh $PI "ls -d ~/grabador_vuelo/datos/sesion_* 2>/dev/null | sort | tail -$((N + SALTAR)) | head -$N"); do
    scp -rq "$PI:$s" "$DEST/grabador/" && echo "  bajada $(basename "$s")"
done

echo "== CSV de aterrizar.py:"
for f in $(ssh $PI "ls -t ~/mav/logs/*.csv 2>/dev/null | head -$N"); do
    scp -q "$PI:$f" "$DEST/mav/" && echo "  bajado $(basename "$f")"
done
scp -q "$PI:/tmp/aterrizar_vuelo.log" "$DEST/mav/" 2>/dev/null && echo "  bajada consola aterrizar_vuelo.log"

if ssh $PI 'test -d ~/dron_real/logs_real'; then
    echo "== Control de la simulacion (dron_real/logs_real):"
    scp -rq "$PI:dron_real/logs_real/." "$DEST/dron_real/" && ls "$DEST/dron_real" | sed 's/^/  /'
fi

echo "== .bin de la Pixhawk (aterrizar.py y fc.py deben estar apagados: usan el puerto 14551)"
scp -q ~/dron_f450/f450_para_alberto/mediciones/logs_list.py "$PI:/tmp/logs_list.py"
ssh $PI "cd /tmp && python3 logs_list.py" | tee "$DEST/bin/lista_logs.txt"
IDS=${BIN:-$(awk '$1=="log"{print $2}' "$DEST/bin/lista_logs.txt" | sort -n | tail -$((N + SALTAR)) | head -$N | tr '\n' ' ')}
if [ -n "${IDS// /}" ]; then
    echo "  bajando logs: $IDS (puede tardar varios minutos)"
    ssh $PI "cd /tmp && python3 logs_list.py --get $IDS" | grep -v '^log .*KiB'
    for i in $IDS; do scp -q "$PI:/tmp/bin/$i.bin" "$DEST/bin/" && echo "  bajado $i.bin"; done
fi

echo
echo "Listo: $DEST"
du -sh "$DEST"/* 2>/dev/null
