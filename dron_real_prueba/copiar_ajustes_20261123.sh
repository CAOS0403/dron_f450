#!/bin/bash
# Copia a la Pi los ajustes del 23 nov (noche): lazo vertical de --tiempo-real y detector con anillo.
#   bash ~/dron_450/dron_f450/dron_real_prueba/copiar_ajustes_20261123.sh [pi-v6|pi|pi-wifi]
# Respaldo en la Pi: <archivo>.bak_20261124 (para volver: cp X.bak_20261124 X).
set -uo pipefail
PI=${1:-pi-v6}
AQUI="$(cd "$(dirname "$0")" && pwd)"
ARCH=(scripts/aterrizaje_tiempo_real.py real/detector_anillo.py real/aterrizaje_f450.py)

ssh -o ConnectTimeout=10 "$PI" true || { echo "La Pi ($PI) no responde"; exit 1; }
for f in "${ARCH[@]}"; do python3 -m py_compile "$AQUI/pi/$f" || exit 1; done

echo "== Respaldo en la Pi"
ssh "$PI" "cd ~/dron_real && for f in ${ARCH[*]}; do [ -e \$f.bak_20261124 ] || cp -p \$f \$f.bak_20261124; echo \"  \$f.bak_20261124\"; done" || exit 1

echo "== Copia"
for f in "${ARCH[@]}"; do scp -q "$AQUI/pi/$f" "$PI:dron_real/$f" || exit 1; done

echo "== Verificacion (sha256 local = Pi, y compila en la Pi)"
ok=1
for f in "${ARCH[@]}"; do
    l=$(sha256sum "$AQUI/pi/$f" | cut -c1-12)
    r=$(ssh "$PI" "sha256sum ~/dron_real/$f" | cut -c1-12)
    [ "$l" = "$r" ] && echo "  ok  $l $f" || { echo "  MAL $l != $r $f"; ok=0; }
done
ssh "$PI" "cd ~/dron_real && python3 -m py_compile ${ARCH[*]} && echo '  compila en la Pi'" || ok=0
[ $ok = 1 ] && echo "Listo." || { echo "Algo fallo: revisa arriba"; exit 1; }
