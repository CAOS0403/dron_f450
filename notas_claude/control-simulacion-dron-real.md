---
name: control-simulacion-dron-real
description: "dron_real_prueba/ es OTRO control (aterrizaje_pd_ff.py de la simulación), separado de aterrizar.py; cómo se adaptó al F450 el 2026-11-19"
metadata:
  node_type: memory
  type: project
  originSessionId: cfde6806-55a2-446e-a54d-d5c6f25feb8f
  modified: 2026-11-20T02:55:58.315Z
---

El zip `dron_real_prueba.zip` (19 nov 2026) es un controlador distinto al nuestro, probado en Gazebo+SITL. El usuario pidió tratarlo como otro control y poder probarlo en el dron real. Está en `~/dron_f450/dron_real_prueba/`; en el Pi va en `~/dron_real` (el nuestro sigue en `~/mav`).

Adaptaciones agregadas sin tocar los archivos originales (los sha256 de pi/VERSION.txt deben seguir valiendo): `instalar_en_pi.sh` (ruedas bajadas en la laptop), `pi/dron_real.sh` (seco/volar/-anillo, para stream_vuelo y aterrizar.py), `real/aterrizaje_f450.py` + `config_f450.json` (centro del ID 2 medido), `real/detector_anillo.py` (opcional `--anillo`, IDs 10-17), `traer_y_analizar.sh`.

**Why:** comparar ambos controles en el mismo dron y pad sin mezclar código; el paquete debe seguir siendo "el que se simuló".
**How to apply:** no editar los archivos originales del paquete; meter cambios en capas aparte. Al 19 nov no se había instalado en el Pi (no respondía). Plataforma: [[plataforma-oscilante-z]].
