#!/usr/bin/env bash
# Analisis despues del vuelo, en la PC (Python 3 con numpy, scipy, pandas y matplotlib).
#
#   ./analizar_vuelo.sh logs_vuelo/<fecha> [opciones de comparar_vuelo_sim.py]
#   p. ej.  ./analizar_vuelo.sh logs_vuelo/2026-11-20 --condicion zz --freq-plataforma 0.2
#
# Escribe en logs_vuelo/<fecha>/analisis/:
#   <log>.png + graficar_<log>.txt   tools/graficar_log.py de cada aterrizaje_*.csv
#   resumen_intentos.txt             tools/comparar_resumen.py (criterio 10 cm)
#   grabador.txt                     tools/analizar_vuelo_f450.py, si hay sesiones del grabador
#                                    (alineadas con los logs del script por el roll)
#   informe_vs_simulacion.md         tools/comparar_vuelo_sim.py: vuelo frente a la campana B4
set -uo pipefail
if [ $# -lt 1 ]; then sed -n '2,13p' "$0"; exit 1; fi
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# paquete: pc/tools junto a este script; repositorio: paquete_pi/analisis -> ../../tools
if [ -d "$AQUI/tools" ]; then BASE="$AQUI"; else BASE="$(cd "$AQUI/../.." && pwd)"; fi
for h in graficar_log comparar_resumen comparar_vuelo_sim analizar_vuelo_f450; do
    [ -f "$BASE/tools/$h.py" ] || { echo "No encuentro $BASE/tools/$h.py" >&2; exit 1; }
done
PY="${PYTHON:-python3}"
V="$(cd "$1" && pwd)"; shift
LR="$V/logs_real"; [ -d "$LR" ] || LR="$V"
OUT="$V/analisis"; mkdir -p "$OUT"

echo "== graficar_log.py"
for f in "$LR"/aterrizaje_*.csv; do
    [ -e "$f" ] || continue
    MPLBACKEND=Agg "$PY" "$BASE/tools/graficar_log.py" "$f" > "$OUT/graficar_$(basename "${f%.csv}").txt" 2>&1
    mv -f "${f%.csv}.png" "$OUT/" 2>/dev/null
    echo "   $(basename "$f")"
done

echo "== comparar_resumen.py"
[ -f "$LR/resumen.csv" ] && "$PY" "$BASE/tools/comparar_resumen.py" "$LR/resumen.csv" --exy 0.10 \
    | tee "$OUT/resumen_intentos.txt"

echo "== comparar_vuelo_sim.py"
"$PY" "$BASE/tools/comparar_vuelo_sim.py" vuelo "$LR" --salida "$OUT/informe_vs_simulacion.md" \
    --json "$OUT/metricas_intentos.json" --exportar-hover "$OUT/hover" "$@" > /dev/null \
    && echo "   $OUT/informe_vs_simulacion.md"

if [ -d "$V/grabador" ]; then
    echo "== analizar_vuelo_f450.py (grabador)"
    SES=("$V"/grabador/sesion_*)
    "$PY" "$BASE/tools/analizar_vuelo_f450.py" "${SES[@]}" --hover "$OUT"/hover/hover_*.csv \
        --salida "$OUT/grabador.txt" > /dev/null && echo "   $OUT/grabador.txt"
fi
echo "Listo: $OUT"
