---
name: plataforma-oscilante-z
description: "Calibración de la plataforma oscilante (0.126 Hz, ±6 cm) y el modo osc de aterrizar.py creado el 2026-11-19"
metadata:
  node_type: memory
  type: project
  originSessionId: eef83756-fd19-4ddc-a486-f277b2addbb3
  modified: 2026-11-20T01:24:43.067Z
---

La plataforma real oscila en Z a ~0.126 Hz (periodo 7.9 s), ±6 cm, medido en el vuelo registrar-seco del 2026-11-19 (posiblemente con el dron sostenido). El layout de ArUcos se recalibró ese día (pad_layout_20261119.json; ID 10 en (-116, +120) mm).

El 2026-11-19 se creó `codigo_pi/aterrizaje_osc_logic.py` + `aterrizar.py --modo osc` (`aterrizar.sh osc` / `osc-seco`). Hasta esa fecha no se había volado.

El vuelo del 2026-11-19 (osc-seco, grabador sesion_081, log aterrizar_20261023_071532.csv con la hora del Pi mal) se hizo en STABILIZE con el dron SOSTENIDO: subía con gas al 25 % (el hover es 0.53). Aun así, entre 205 y 224 s la cámara confirmó 0.128 Hz ±6.5 cm. En ese vuelo la altura del EKF y la del barómetro vagaron ±0.3 m, así que no sirven para estimar la altura del pad.

**Why:** La respuesta vertical del dron (retraso de 0.3 s + constante de 0.8 s) no deja frenar a 0.15 m. Por eso la sincronización con el pad se decide a alt_seguir (0.40 m), ~2.8 s antes del contacto.
**How to apply:** Para probar cambios usa `sim_aterrizaje.py --amp 0 --amp-z 0.06 --osc --t-previo 10`. El caso por defecto (±15 cm horizontales) ya fallaba 0/N antes de estos cambios. OpenCV solo está en ~/venv_sitl.
