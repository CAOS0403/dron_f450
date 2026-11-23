#!/bin/bash
# Campaña: efecto de la telemetria vertical del F450 (barometro sin GPS) en el aterrizaje
cd "$(dirname "$0")/.."
R=5
for f in 0.1 0.2 0.3; do
  comun="--estimador armonico --freq $f --sync --salida actitud --logdir logs_sensores"
  python3 tools/prueba_offline.py --freq $f --rtf 3 --repeticiones $R -- $comun --etiqueta "A ideal 50Hz | $f"
  python3 tools/prueba_offline.py --freq $f --rtf 3 --repeticiones $R --sensores-f450 -- $comun --fuente-z local --etiqueta "B baro 50Hz | $f"
  python3 tools/prueba_offline.py --freq $f --rtf 3 --repeticiones $R --sensores-f450 -- $comun --fuente-z vz --etiqueta "C vz 50Hz | $f"
  python3 tools/prueba_offline.py --freq $f --rtf 3 --repeticiones $R --sensores-f450 --telem-hz 4 -- $comun --fuente-z local --etiqueta "D baro 4Hz | $f"
  python3 tools/prueba_offline.py --freq $f --rtf 3 --repeticiones $R --sensores-f450 --telem-hz 4 -- $comun --fuente-z vz --etiqueta "E vz 4Hz | $f"
done
