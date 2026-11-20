#!/bin/bash
# Pruebas de banco del F450 por la Wi-Fi de la Pi (red dron-pi), sin cable Ethernet.
# Se corre en la laptop, en la terminal de Ubuntu (WSL):
#     bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh            # instala, corre las pruebas y trae resultados
#     bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh --traer    # solo trae los resultados de la ultima sesion
#
# 1. Copia a la Pi la version actual de los scripts de prueba (pruebas_banco.sh, evaluar.py,
#    con_video.py, visor_video.py). No toca config_dron.json ni nada mas.
# 2. Corre las pruebas dentro de tmux: si se cae la Wi-Fi, vuelve a correr este mismo comando
#    y continua donde ibas (no empieza de nuevo).
# 3. Al terminar copia la carpeta banco_NN a ~/dron_f450/f450_para_alberto/resultados_banco/ en la laptop,
#    para revisarla despues aunque la laptop ya no este en la red de la Pi.

PI=pi-wifi
IP=10.42.0.1
AQUI=~/dron_f450/f450_para_alberto
SRC=$AQUI/entrega2
DEST=$AQUI/resultados_banco
SSH="ssh -o ConnectTimeout=8"

if ! ping -c1 -W3 $IP >/dev/null 2>&1 && ! $SSH -o BatchMode=yes $PI true 2>/dev/null; then
  echo "No veo la Pi en $IP."
  echo "  - Conecta la laptop a la red Wi-Fi 'dron-pi' (clave en el perfil dron-ap de la Pi)."
  echo "  - Si la Pi se acaba de encender, espera ~1 min."
  echo "  - Si usas NordVPN, desactivalo o activa 'LAN discovery': puede bloquear la red local."
  exit 1
fi

traer() {
  mkdir -p "$DEST"
  local d
  d=$($SSH $PI 'ls -d ~/dron_f450_sim/salidas_prueba/banco_* 2>/dev/null | sort -V | tail -1')
  [ -z "$d" ] && { echo "No hay carpetas banco_* en la Pi."; return 1; }
  echo "Copiando $(basename "$d") a $DEST/ ..."
  scp -q -r "$PI:$d" "$DEST/" && echo "Listo: $DEST/$(basename "$d")"
}

if [ "$1" = "--traer" ]; then traer; exit; fi

echo "Instalando los scripts de prueba en la Pi..."
for f in pruebas_banco.sh evaluar.py con_video.py visor_video.py; do
  scp -q "$SRC/$f" "$PI:dron_f450_sim/$f.nuevo" || { echo "No pude copiar $f"; exit 1; }
done
# mv atomico: si una sesion vieja sigue abierta en tmux, no se rompe
$SSH $PI 'cd ~/dron_f450_sim && for f in pruebas_banco.sh evaluar.py con_video.py visor_video.py; do mv -f $f.nuevo $f; done; bash -n pruebas_banco.sh' \
  || { echo "Fallo la instalacion en la Pi."; exit 1; }

echo
echo "Abre el video en el navegador:  http://$IP:8000"
echo "Si la Wi-Fi se cae, vuelve a correr:  bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh"
echo
if $SSH $PI 'command -v tmux >/dev/null'; then
  # -A: si ya hay una sesion 'banco' (por ejemplo, tras perder la Wi-Fi), se reengancha a ella
  $SSH -t $PI "tmux new-session -A -s banco 'bash ~/dron_f450_sim/pruebas_banco.sh; echo; read -r -p \"Enter para cerrar \" _'"
else
  echo "(tmux no esta en la Pi: si se cae la Wi-Fi, la prueba en curso se pierde)"
  $SSH -t $PI 'bash ~/dron_f450_sim/pruebas_banco.sh'
fi

echo
if ! $SSH -o BatchMode=yes $PI true 2>/dev/null; then
  echo "Se perdio la conexion con la Pi. Reconecta la laptop a 'dron-pi' y vuelve a correr:"
  echo "  bash ~/dron_f450/f450_para_alberto/pruebas_wifi.sh     (continua la prueba donde ibas)"
  exit 1
fi
if $SSH $PI 'tmux has-session -t banco 2>/dev/null'; then
  echo "La sesion de pruebas sigue abierta en la Pi (se cortaria la conexion)."
  echo "Vuelve a correr este comando para continuar. Cuando termine, se copian los resultados."
  exit 0
fi
traer
echo
echo "Ahora puedes regresar la laptop a tu red normal y avisarle a Claude."
