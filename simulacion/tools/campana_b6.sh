#!/usr/bin/env bash
# Campana B6 (1 dic 2026): reduce la ventana de contacto la |v_rel| al tocar? Protocolo fijado antes de
# correr en resultados_offline/campana_B6_protocolo.md (brazos, semillas, metricas, pruebas).
#
# Condicion unica "como en vuelo": azar 0.2-0.5 Hz, 10 cm de carrera (--amp 0.05 = semiamplitud), zigzag,
# realismo B5 completo, --retardo-vz-extra calibrado (resultados_offline/campana_B6_calibracion.md).
#   A: ventana completa             --sync-modo tiempo_real
#   B: sin modelo del retardo       A + --rt-retardo-z 0 --rt-tau-z 0.02
#   C: sin compuerta de velocidad   A + --rt-v-contacto 5 --rt-v-contacto-max 5
# Semillas de realismo 7001-7020, las mismas en los tres brazos, intercaladas A1 B1 C1 A2 ... C20.
# Falla de entorno (sin fila nueva en resumen.csv) -> se repite con la misma semilla y se anota en
# logs/<raiz>/repeticiones.txt. Reanudable: se salta (brazo, semilla) que ya tiene fila.
# Uso: tools/campana_b6.sh principal    (logs/B6/{A,B,C})
#      tools/campana_b6.sh humo         (logs/B6_humo/{A,B,C}, semilla 7999, un intento por brazo; no cuenta)
cd "$(dirname "$0")/.."
SEXTRA=__SEXTRA__                    # --retardo-vz-extra calibrado (se fija en el commit del protocolo)
SESION=b6sim                         # NO usar el nombre de otra sesion de tmux: campana_gazebo.py la mata
COND="--perfil azar --freq 0.2 --freq2 0.5 --amp 0.05 --semilla-plat 31 --xy zigzag"
BASE="--sync-modo tiempo_real --retardo-vz-extra $SEXTRA"
declare -A BRAZO=(
  [A]="$BASE"
  [B]="$BASE --rt-retardo-z 0 --rt-tau-z 0.02"
  [C]="$BASE --rt-v-contacto 5 --rt-v-contacto-max 5"
)
case "$1" in
  principal) RAIZ=B6; SEMILLAS=$(seq 7001 7020) ;;
  humo) RAIZ=B6_humo; SEMILLAS=7999 ;;
  *) echo "uso: $0 principal|humo"; exit 1 ;;
esac
[[ "$SEXTRA" == __* ]] && { echo "falta fijar SEXTRA (calibracion)"; exit 1; }
mkdir -p "logs/$RAIZ"
REP="logs/$RAIZ/repeticiones.txt"

hecho() {  # brazo semilla -> 0 si ya hay fila
  local f="logs/$RAIZ/$1/resumen.csv"
  [ -f "$f" ] && grep -q "semilla-$2[ ,\"]" "$f"
}
filas() { local f="logs/$RAIZ/$1/resumen.csv"; [ -f "$f" ] && echo $(( $(wc -l < "$f") - 1 )) || echo 0; }

cerrar() {
  for v in osc sitl gz; do tmux send-keys -t "$SESION:$v" C-c "" 2>/dev/null; done
  sleep 3
  pkill -f "/build/sitl/bin/arducopter" 2>/dev/null
  pkill -f "^xterm -iconic" 2>/dev/null
  tmux kill-session -t "$SESION" 2>/dev/null
  sleep 2
}
lanzar() {  # Gazebo + oscilador + SITL, parametros del F450 verificados; quedan corriendo (--dejar)
  cerrar
  echo "[$(date +%H:%M:%S)] lanzo Gazebo + SITL" | tee -a "logs/$RAIZ/sesiones.txt"
  /usr/bin/python3 tools/campana_gazebo.py --nombre "$RAIZ/sesion" --corridas 0 --dejar --sesion "$SESION" $COND
  N_SESION=0
}
vivo() { pgrep -f "gz sim" >/dev/null && pgrep -f "/build/sitl/bin/arducopter" >/dev/null; }

lanzar
for s in $SEMILLAS; do
  for b in A B C; do
    hecho "$b" "$s" && continue
    for intento in 1 2 3 4 5 6; do
      if ! vivo || [ "$N_SESION" -ge 15 ] || [ "$intento" -eq 4 ]; then lanzar; fi
      n0=$(filas "$b")
      echo "[$(date +%H:%M:%S)] $RAIZ/$b semilla $s (intento $intento)"
      /usr/bin/python3 tools/campana_gazebo.py --nombre "$RAIZ/$b" --corridas 1 --semilla "$s" \
          --sin-lanzar --dejar --sesion "$SESION" $COND -- ${BRAZO[$b]}
      N_SESION=$((N_SESION + 1))
      if [ "$(filas "$b")" -gt "$n0" ]; then break; fi
      echo "$(date '+%Y-%m-%d %H:%M:%S') $b semilla $s: sin fila nueva (entorno), se repite con la misma semilla" \
          | tee -a "$REP"
    done
  done
done
cerrar
echo "[$(date +%H:%M:%S)] campana $RAIZ terminada"
