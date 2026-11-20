#!/bin/bash
# Instala el control de la SIMULACION (este paquete) en el Pi del F450, en ~/dron_real.
# Es otro control, aparte de ~/mav/aterrizar.py: no toca ~/mav, MAVProxy, el grabador ni la Pixhawk.
#
#   bash ~/dron_f450/dron_real_prueba/instalar_en_pi.sh [pi|pi-wifi] [--sin-venv]
#
# Que hace:
#   1. copia pi/ a ~/dron_real (rsync; logs_real/ y .venv/ del Pi no se tocan).
#   2. baja EN LA LAPTOP las ruedas aarch64 de requisitos_<debian>.txt (version y hash fijos) y las
#      copia al Pi: el Pi no necesita internet.
#   3. crea ~/dron_real/.venv (--system-site-packages, para picamera2 de apt) e instala las ruedas
#      sin internet. Si el Pi no puede crear venvs (falta python3-venv) o con --sin-venv, se usa el
#      Python del sistema (OpenCV 4.10 de apt; README del paquete, seccion 3.3).
#   4. corre real/verificar_instalacion.py y la autoprueba del detector con anillo.
# No arranca el control. Despues:  ssh pi '~/dron_real/dron_real.sh seco'
set -uo pipefail
PI=${1:-pi}
SIN_VENV=0; [ "${2:-}" = "--sin-venv" ] && SIN_VENV=1
AQUI="$(cd "$(dirname "$0")" && pwd)"
PYL=${PY_LAPTOP:-$HOME/venv_sitl/bin/python}       # Python de la laptop con pip
[ -x "$PYL" ] || PYL=python3

ssh -o ConnectTimeout=10 $PI true || { echo "El Pi ($PI) no responde"; exit 1; }
read -r COD ARQ PYV < <(ssh $PI '. /etc/os-release; echo "$VERSION_CODENAME $(uname -m) $(python3 -c "import sys;print(f\"{sys.version_info[0]}{sys.version_info[1]}\")")"')
echo "Pi: $COD $ARQ Python $PYV"
[ "$ARQ" = aarch64 ] || { echo "Se espera aarch64"; exit 1; }
case "$COD" in
  trixie|bookworm) REQ="requisitos_$COD.txt" ;;
  *) echo "Debian '$COD' no previsto; usa --sin-venv"; SIN_VENV=1 ;;
esac

echo "== 1/4 copiando pi/ -> $PI:dron_real"
rsync -a --exclude __pycache__ --exclude .venv --exclude logs_real --exclude ruedas "$AQUI/pi/" "$PI:dron_real/" || exit 1
ssh $PI 'chmod +x ~/dron_real/*.sh'

if [ $SIN_VENV = 0 ]; then
    echo "== 2/4 ruedas aarch64 para Python $PYV ($REQ), bajadas en la laptop"
    RUEDAS="$AQUI/.ruedas_${COD}_cp$PYV"
    mkdir -p "$RUEDAS"
    "$PYL" -m pip download -q --only-binary=:all: --no-deps --require-hashes \
        --platform manylinux_2_28_aarch64 --platform manylinux_2_17_aarch64 --platform manylinux2014_aarch64 \
        --python-version "$PYV" --implementation cp -r "$AQUI/pi/$REQ" -d "$RUEDAS" \
      && rsync -a "$RUEDAS/" "$PI:dron_real/ruedas/" || { echo "No pude bajar o copiar las ruedas: se usa el Python del sistema"; SIN_VENV=1; }
fi

if [ $SIN_VENV = 0 ]; then
    echo "== 3/4 venv en el Pi (sin internet)"
    ssh $PI "cd ~/dron_real && { [ -x .venv/bin/python ] || python3 -m venv --system-site-packages .venv; } \
        && .venv/bin/python -m pip install -q --no-index --find-links ruedas --only-binary=:all: --require-hashes -r $REQ \
        && .venv/bin/python -m pip freeze --all > versiones_instaladas.txt" \
      || { echo "El venv fallo (falta python3-venv?): se borra y se usa el Python del sistema"; ssh $PI 'rm -rf ~/dron_real/.venv'; SIN_VENV=1; }
fi
[ $SIN_VENV = 1 ] && echo "== 3/4 sin venv: Python del sistema (OpenCV de apt)"

echo "== 4/4 verificacion en el Pi"
# la camara la tiene stream_vuelo: se para un momento para que verificar_instalacion la vea
ssh $PI 'cd ~/dron_real; PY=.venv/bin/python; [ -x $PY ] || PY=python3
  ON=0; systemctl --user is-active --quiet stream_vuelo && { ON=1; systemctl --user stop stream_vuelo; sleep 1; }
  if pgrep -f "[p]ython3 (aterrizar|hover_1m).py" >/dev/null; then echo "(aterrizar.py corre y tiene la camara: la prueba de camara puede fallar)"; fi
  $PY real/verificar_instalacion.py; R=$?
  $PY real/autoprueba_anillo.py || R=1
  [ $ON = 1 ] && systemctl --user start stream_vuelo
  python3 -m py_compile real/*.py scripts/*.py && echo "compila bien"
  exit $R'
R=$?
echo
[ $R = 0 ] && echo "Listo en $PI:~/dron_real.  Primero:  ssh $PI '~/dron_real/dron_real.sh camara 30'" \
           || echo "La verificacion encontro fallas (arriba): revisar antes de volar."
exit $R
