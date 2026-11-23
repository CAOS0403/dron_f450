#!/usr/bin/env bash
# Verificacion en Gazebo de un cambio (CLAUDE.md, reglas de realismo 3): N corridas por condicion,
# Z sola y Z + zigzag a 0.1 / 0.2 / 0.3 Hz, con todo lo del F450 (tools/campana_gazebo.py).
# Uso: tools/verificar_gazebo.sh <nombre> [corridas=3] [-- opciones extra del control]
# Logs en logs/<nombre>/<z|zz>_<f>/. Se puede reanudar: cada condicion agrega intentos.
cd "$(dirname "$0")/.."
N=$1; R=${2:-3}; shift 2 2>/dev/null
for f in 0.1 0.2 0.3; do
  /usr/bin/python3 tools/campana_gazebo.py --nombre ${N}/z_$f --freq $f --corridas $R "$@"
  /usr/bin/python3 tools/campana_gazebo.py --nombre ${N}/zz_$f --freq $f --xy zigzag --corridas $R "$@"
done
