# Historial técnico del trabajo de control (SO2), 16 oct – 13 nov 2026

Resumen cronológico de lo que se hizo, en el orden en que pasó, con las decisiones y por qué se tomaron. Los detalles de cada etapa están en los reportes `REPORTE_F450_1..4` de esta carpeta (escritos para Alberto, que hace la simulación) y en `../RESULTADOS_SO2.md`.

## Octubre: integración

- **16–22 oct.** Raspberry Pi 5 con cámara OV9281 (global shutter, mono) en CSI. Calibración de la cámara. Enlace MAVLink con la Pixhawk 1 (ArduCopter 4.7.1) por USB con MAVProxy como servicio. Primer controlador `precland.py`: ArUco → compensación de inclinación (`cam_to_level`) → PD + feedforward (`pdff.py`) → `SET_ATTITUDE_TARGET`. Prueba de signos en banco: adelante → pitch < 0, derecha → roll > 0 en ~97 % de las muestras. Se descubrió que la fuente de la Pi provocaba apagones.
- **22 oct.** Falló una segunda Pi (SDRAM). Red Wi-Fi propia del dron (`dron-pi`) para operar sin cable.

## 3–6 nov: datos para la simulación

- Recalibración de la cámara (40 fotos, RMS 0.121 px) con arranque múltiple porque la calibración simple convergía a una solución falsa.
- Mediciones en banco de latencias (sensor → resultado ~16–23 ms), ruido de sensores y parámetros → entregas 1 y 2 para Alberto.
- Grabador de vuelo a 50 Hz (`grabador_vuelo`) instalado como servicio.

## 9–11 nov: el dron vuela bien

- Enlace Pi–Pixhawk movido a **UART** (TELEM2 a 921600) porque conectar el USB en caliente apagaba la Pi.
- Corrección de la orientación del vehículo (nariz en los brazos rojos: `FRAME_TYPE` 18 + mapeo de salidas), prueba de reacción de motores con el dron inclinado a mano, calibración de radio, ESC, acelerómetro y brújula.
- **10 nov, incidente:** al entrar a GUIDED_NOGPS el dron subió de 1.1 a 2.7 m en 1.4 s aunque el script pedía bajar. Causa: vibración alta (z 25–33 m/s², clipping) que arruinó la estimación vertical del EKF. Se remontó la Pixhawk y se recalibró todo: vibración z bajó a 16–19, sin desbalance de motores. ALT_HOLD verificado.
- `hover_1m.py`: PD horizontal + altura fija sobre el pad, con **abortos automáticos a ALT_HOLD** (entrada sin marcador o fuera de altura, subida rápida, inclinación > 15°, marcador perdido > 1.5 s, enlace viejo, batería baja). Probados en banco.
- **Pad anidado:** el ID 2 está dentro de una celda del ID 1 y estorbaba su detección → detector de tres pasadas (`pad_aruco.py`).
- **Orientación de la cámara (`cam_yaw`):** la comprobación visual daba 0°, pero una regresión con los datos de vuelo (pendiente del error contra la inclinación) mostró que era **180°**; con 0° el controlador empujaba el dron lejos del pad. Esto explicaba los primeros vuelos en GUIDED fallidos.

## 12 nov: primeros lazos cerrados exitosos

- **Hover a 1 m:** 72.6 s, error mediano 6.6 cm, altura 1.014 ± 0.034 m. Confirmó `cam_yaw` = 180 en vuelo.
- **Primer aterrizaje automático (v1):** bajada a 0.15 m/s solo si centrado, LAND a 0.12 m. Paso del ID 1 al ID 2 a 0.36 m sin salto.
- **Pad movido a mano (v2):** 6 intentos, 4 LAND, pero todos por perder el pad debajo de 0.40 m (último tramo a ciegas).
- **v3 (máquina de estados):** SEGUIR a una altura fija hasta estar "seguro" (error y velocidad relativa bajos durante 0.5 s), FINAL siguiendo al pad, y si se pierde, **REENGANCHAR** (subir y reintentar) en vez de aterrizar a ciegas. Ganancias más altas cerca del pad y estimación de la aceleración del pad como feedforward. Lógica separada (`aterrizaje_logic.py`) y simulador propio (`sim_aterrizaje.py`). Carlos pidió bajar la altura de seguimiento de 0.60 a 0.40 m.

## 13 nov: anillo de marcadores y contacto suave

- **Anillo de 8 marcadores de 30 mm** alrededor del ID 1 (cuadrícula de ~20 cm). Calibración automática del layout con la cámara (`calibrar_pad.py`) y **pose fusionada** de todos los marcadores visibles (`pad_multi.py`). El lazo bajó de ~55 a ~34 Hz → **detector rápido** que lo devolvió a 56–60 Hz.
- **Vuelo con anillo (v3):** aterrizaje en 6.9 s, LAND con 3 cm de error, pero contacto a ~0.57 m/s (brusco).
- **v4:** frenado y fase TOQUE (el script baja él mismo hasta apoyarse). Contacto bajó a 0.34–0.40 m/s, todavía arriba de 0.3. De 5 intentos con el pad movido, 3 aterrizaron, 1 aborto y 1 en que el piloto tomó el mando tras 49 s sin llegar a "seguro".
- **Identificación vertical:** el dron sigue la velocidad vertical pedida con ~0.3 s de retraso + 0.8 s de constante de tiempo. Explica el contacto brusco y la altura mal mantenida. **v6** ajustada para eso (más ganancia vertical cerca del pad, bajadas más lentas y anticipadas); mejora clara en simulación, **sin volar**.
- **Modo de registro** para la plataforma que oscila en altura (hover 30 s, escalones de velocidad vertical, estimador senoidal de la altura del pad), **sin volar** al cerrar este paquete.

## Decisiones de diseño que vale la pena explicar en el reporte

1. **Lazo externo en la Pi, lazo interno en la Pixhawk** (GUIDED_NOGPS con actitud + velocidad vertical): no hay GPS ni flujo óptico; la cámara es el único sensor de posición, y así se aprovecha el control de actitud probado de ArduPilot.
2. **Compensación de inclinación antes del PD:** sin ella, la propia inclinación del dron aparece como error y realimenta.
3. **Seguridad primero:** el script nunca arma ni despega; el piloto entra y sale con una perilla; abortos automáticos a ALT_HOLD; en el aterrizaje se prefiere subir y reintentar a bajar a ciegas.
4. **Marcadores en varias escalas** (180 mm, 30 mm en anillo, 20 mm anidado) con una sola pose fusionada: cubre desde 1.8 m hasta el contacto.
5. **Simulación calibrada con datos reales** antes de cada cambio en vuelo.
