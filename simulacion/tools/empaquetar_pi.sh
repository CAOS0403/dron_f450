#!/usr/bin/env bash
# Arma el paquete para el dron real desde el repositorio dron_f450 (carpeta simulacion/).
#
#   tools/empaquetar_pi.sh "/mnt/c/Users/Alberto Palacios/Documents/dron_real_prueba"
#
# Resultado:
#   <destino>/README.md
#   <destino>/pi/   -> se copia completa a la Raspberry Pi como ~/dron_real
#                      (instalar_pi.sh, requisitos_*.txt, scripts/, real/, VERSION.txt)
#   <destino>/pc/   -> analisis en la PC (tools/, copiar_logs.sh, analizar_vuelo.sh,
#                      referencia_simulacion.json, requisitos_pc.txt)
# El paquete se arma desde el ultimo commit (git archive): lo no confirmado no entra.
set -euo pipefail
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="${1:?destino}"
cd "$RAIZ"
if [ -n "$(git status --porcelain -- scripts real paquete_pi tools)" ]; then
    echo "AVISO: hay cambios sin commit en scripts/ real/ paquete_pi/ tools/; el paquete usa el ultimo commit." >&2
fi
HASH="$(git rev-parse HEAD)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
git archive HEAD scripts/aterrizaje_pd_ff.py scripts/vision_pad.py \
    real/aterrizaje_real.py real/entradas_pi.py real/prueba_camara.py real/verificar_instalacion.py \
    real/config_dron.json real/calib.json real/calib.npz \
    tools/graficar_log.py tools/comparar_resumen.py tools/analizar_vuelo_f450.py tools/comparar_vuelo_sim.py \
    paquete_pi | tar -x -C "$TMP"

rm -rf "$DEST/pi" "$DEST/pc"
mkdir -p "$DEST/pi" "$DEST/pc"
# --- Raspberry Pi: solo lo que corre en el dron
cp -r "$TMP/scripts" "$TMP/real" "$DEST/pi/"
cp "$TMP/paquete_pi/instalar_pi.sh" "$TMP/paquete_pi/requisitos_trixie.txt" \
   "$TMP/paquete_pi/requisitos_bookworm.txt" "$DEST/pi/"
# --- PC: analisis
cp -r "$TMP/tools" "$DEST/pc/"
cp "$TMP/paquete_pi/analisis/"* "$DEST/pc/"
cp "$TMP/paquete_pi/README.md" "$DEST/README.md"
{
    echo "Repositorio dron_f450 (simulacion/), rama $(git rev-parse --abbrev-ref HEAD), commit $HASH"
    echo "Armado el $(date '+%Y-%m-%d %H:%M')"
    echo
    echo "sha256 de los archivos que corren en el dron:"
    (cd "$DEST/pi" && find . -type f ! -name VERSION.txt | sort | xargs sha256sum)
} > "$DEST/pi/VERSION.txt"
cp "$DEST/pi/VERSION.txt" "$DEST/pc/VERSION.txt"
chmod +x "$DEST/pi/instalar_pi.sh" "$DEST/pc/"*.sh
echo "Paquete del commit ${HASH:0:7} en $DEST"
(cd "$DEST" && find . -type f | sort)
