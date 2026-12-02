#!/bin/bash
# Simulacion del F450 (ArduCopter 4.7.1 SITL, sin GPS) + panel de ordenes en el navegador.
#   bash ~/dron_f450/f450_sim_panel/simular.sh          -> abre http://localhost:8080
# Ctrl+C para terminar. Cada arranque empieza limpio (borra la memoria de parametros del simulador).
# Mission Planner / QGroundControl (opcional): conectar por TCP a 127.0.0.1 puerto 5762.
AQUI=$(cd "$(dirname "$0")" && pwd)
AP=~/ardupilot
export PATH=~/venv_sitl/bin:$PATH
mkdir -p "$AQUI/sitl_run" && cd "$AQUI/sitl_run" || exit 1
PARAMS="$AP/Tools/autotest/default_params/copter.parm,$AQUI/f450_realismo.parm,$AQUI/f450_singps.parm"
echo "Arrancando simulador (sin GPS, parametros del F450)..."
"$AP/build/sitl/bin/arducopter" --model quad --speedup 1 -I0 -w \
    --home 25.6514,-100.2895,540,0 --defaults "$PARAMS" > sitl.log 2>&1 &
SITL=$!
trap 'kill $SITL 2>/dev/null; exit' INT TERM EXIT
sleep 3
python3 "$AQUI/panel_dron.py" --mav tcp:127.0.0.1:5760 "$@"
