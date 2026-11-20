#!/bin/bash
# Copia el aterrizaje v3 al Pi y lo arranca en seco (no manda nada). Uso: bash ~/dron_f450/codigo_pi/instalar_en_pi.sh [pi|pi-wifi]
PI=${1:-pi}
cd "$(dirname "$0")" || exit 1
ssh -o ConnectTimeout=10 $PI 'cp -n ~/mav/aterrizar.py ~/mav/aterrizar.py.v2; true' || { echo "El Pi no responde"; exit 1; }
scp -q aterrizar.py aterrizaje_logic.py aterrizar.sh pad_multi.py calibrar_pad.py registro_logic.py osc_z.py fc.py $PI:mav/ || exit 1
ssh $PI 'chmod +x ~/mav/aterrizar.sh; cd ~/mav && python3 -m py_compile aterrizar.py aterrizaje_logic.py && echo "compila bien" && ~/mav/aterrizar.sh seco; sleep 5; grep -a -c Traceback /tmp/aterrizar_vuelo.log; ~/mav/aterrizar.sh estado | cut -c1-300'
