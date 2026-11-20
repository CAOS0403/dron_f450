#!/usr/bin/env bash
# Instalacion del aterrizaje autonomo en la Raspberry Pi 5 (Raspberry Pi OS de 64 bits).
#
#   cd ~/dron_real && ./instalar_pi.sh
#
# Que hace:
#   1. apt: python3-venv y python3-picamera2 (libcamera + picamera2 NO se instalan con pip:
#      dependen de la version de libcamera del sistema).
#   2. venv en ~/dron_real/.venv con --system-site-packages (para ver picamera2 de apt).
#   3. pip con versiones y hashes fijos (requisitos_<version de Debian>.txt), solo ruedas
#      precompiladas: numpy, opencv-python-headless (trae aruco), pymavlink (+ lxml, fastcrc).
#   4. real/verificar_instalacion.py: versiones, autoprueba del detector y camara.
# No toca MAVProxy, mavlink-router, config.txt, servicios ni parametros del Pixhawk.
# Se puede repetir sin problema.
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV="$DIR/.venv"

. /etc/os-release
ARQ="$(uname -m)"
echo "Sistema: $PRETTY_NAME ($ARQ)"
if [ "$ARQ" != "aarch64" ]; then
    echo "ERROR: se espera Raspberry Pi OS de 64 bits (aarch64); este es $ARQ." >&2
    exit 1
fi
case "${VERSION_CODENAME:-}" in
    trixie)   REQ="$DIR/requisitos_trixie.txt" ;;
    bookworm) REQ="$DIR/requisitos_bookworm.txt"
              echo
              echo "AVISO (Bookworm): picamera2 de apt usa numpy 1.24 y OpenCV 5 exige numpy >= 2."
              echo "  Se instala OpenCV 4.10.0.84 + numpy 1.24.2, no las versiones de la simulacion"
              echo "  (OpenCV 5.0.0 + numpy 2.2.6). En imagenes sinteticas la deteccion del pad es"
              echo "  practicamente igual (README, seccion 3.3). Con Raspberry Pi OS Trixie se usan"
              echo "  las mismas versiones que la simulacion."
              echo ;;
    *) echo "ERROR: version de Debian '${VERSION_CODENAME:-?}' no prevista (se esperaba trixie o bookworm)." >&2
       exit 1 ;;
esac

echo "== 1/4 paquetes de apt (pide la contrasena de sudo)"
sudo apt-get update
sudo apt-get install -y --no-install-recommends python3-venv python3-pip python3-picamera2

echo "== 2/4 entorno virtual en $VENV"
if [ ! -x "$VENV/bin/python" ]; then
    python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/python" -c "import sys; print('Python', sys.version.split()[0])"

echo "== 3/4 bibliotecas con version fija ($REQ)"
"$VENV/bin/python" -m pip install --upgrade --only-binary=:all: --require-hashes -r "$REQ"
"$VENV/bin/python" -m pip freeze --all > "$DIR/versiones_instaladas.txt"
echo "   (lista completa en versiones_instaladas.txt)"

echo "== 4/4 verificacion"
if "$VENV/bin/python" "$DIR/real/verificar_instalacion.py"; then
    echo
    echo "Listo. Para usarlo:"
    echo "  source $VENV/bin/activate"
    echo "  python3 $DIR/real/prueba_camara.py --segundos 30"
    echo "  python3 $DIR/real/aterrizaje_real.py            # observar (sin --volar no manda nada)"
else
    echo
    echo "La verificacion encontro fallas (arriba). Revisar antes de volar." >&2
    exit 1
fi
