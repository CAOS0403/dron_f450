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

**23 nov 2026:** el Pi tenía capas del 20 nov que no estaban en el repo (`video_f450.py`, `prueba_camara_f450.py`, cambios a `aterrizaje_f450.py` y `dron_real.sh`); se trajeron al repo. Se agregó `real/registro_seguro.py` (flush/fsync de logs) porque en la sesión 108 la Pi se apagó en vuelo y el CSV quedó vacío. Antes de copiar al Pi, comparar sha256 con la versión del Pi. Respaldo en el Pi: `real/aterrizaje_f450.py.bak_20261123`.

**23 nov 2026 (noche):** el anillo 10-17 ahora se usa POR DEFECTO en `aterrizaje_f450.py` / `dron_real.sh volar|seco` (antes hacía falta `--anillo` y los vuelos 116/119 corrieron sin él). `--sin-anillo` / `volar-sin-anillo` para solo IDs 1 y 2. El detector usado queda en la consola de logs_real/ y en la etiqueta de resumen.csv (`+anillo` / `sin-anillo`). Copiado a la Pi (respaldos `*.bak_20261123b`, `dron_real.sh.bak_20261123`).
