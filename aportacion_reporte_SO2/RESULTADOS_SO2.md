# Resultados de control (SO2): datos verificados para el reporte final

Autor del trabajo: Carlos Alfredo Ortiz Salazar (control, SO2). Equipo 2, *Camera-based accurate landing of a multirotor on oscillating platforms*, MR3002B, Tec de Monterrey, otoño 2026.

Todos los números de este documento salen de los archivos de este paquete. Las métricas por intento se recalculan con `05_analisis/scripts/metricas_vuelos.py` (salida en `05_analisis/salidas/`). Marcas de origen: **[M]** medido en vuelo o banco, **[S]** simulación, **[E]** estimado, **[P]** parámetro leído de la Pixhawk.

> **Fechas.** Las fechas reales de vuelo son el 12 y el 13 de noviembre de 2026. Los nombres de archivo originales del Pi dicen `20261023` porque la Raspberry no tiene reloj ni NTP; ignora esa fecha.

---

## 1. Sistema que se probó

| Elemento | Detalle |
|---|---|
| Dron | F450 quad X, Pixhawk 1 con ArduCopter 4.7.1, batería 3S 2200 mAh (desgastada: 10.0–10.6 V bajo carga) |
| Computadora a bordo | Raspberry Pi 5 (4 GB), enlace MAVLink por UART (TELEM2 ↔ GPIO14/15, 921600 baud) vía MAVProxy |
| Cámara | OV9281 global shutter, monocromática, 1280×800, ~60 fps, mirando hacia abajo; calibración RMS 0.121 px (fx 1125.7) |
| Marcadores (DICT_4X4_50) | ID 1 de 180 mm al centro; ID 2 de 20 mm anidado dentro del ID 1 (a ~21 mm de su centro); **anillo** de 8 marcadores de 30 mm (IDs 10–17) en cuadrícula de 3×3 sin el centro, a ~21 cm (lados) y ~30 cm (esquinas) del centro, desde el 13-nov |
| Modo de vuelo | GUIDED_NOGPS: el script manda `SET_ATTITUDE_TARGET` (roll, pitch, yaw fijo, y "thrust" que con `GUID_OPTIONS=0` es **velocidad vertical**: 0.5 = mantener, (thrust−0.5)·2·2.5 m/s al subir, ·1.5 m/s al bajar) |
| Quién decide | El piloto despega y entra/sale de GUIDED_NOGPS con una perilla (CH5). El script nunca arma ni despega. Puede cambiar el modo solo a ALT_HOLD (aborto) o a LAND (final del aterrizaje) |

### 1.1 Lazo de control

1. **Percepción (cada cuadro, ~60 Hz):** detección ArUco → pose del pad. Desde el 13-nov la pose usa **todas las esquinas de todos los marcadores visibles** a la vez (`solvePnPGeneric` IPPE con el layout calibrado), y entre las dos soluciones elige la que deja el pad horizontal según la actitud del dron.
2. **Compensación de inclinación (`cam_to_level`):** el vector cámara→pad se rota con roll/pitch medidos para obtener el error en un marco nivelado [adelante, derecha, abajo]. Sin esto, inclinarse 5° a 1 m aparenta 9 cm de error.
3. **Lazo externo horizontal PD (+ feedforward desde v3):** `a = kp·e + kd·ė (+ a_ff)`; `pitch = −atan(a_adelante/g)`, `roll = atan(a_derecha·cos(pitch)/g)`, con límite de ángulo. La derivada se filtra (α = 0.3).
4. **Lazo vertical:** velocidad vertical pedida = feedforward de la referencia + `kz·(alt_ref − alt) − kzd·(vz − v_ref)`, limitada.
5. **Pixhawk:** cierra el lazo de actitud y el de velocidad vertical.

### 1.2 Evolución del controlador (versiones en `03_codigo/`)

| Versión | Fecha | Qué cambió | Por qué |
|---|---|---|---|
| hover_1m | 10–12 nov | PD horizontal + altura fija sobre el pad; abortos automáticos a ALT_HOLD | Primer lazo cerrado con cámara |
| aterrizar v1 | 12 nov | Bajada a 0.15 m/s solo si error < 12 cm; LAND a 0.40 m | Primer aterrizaje |
| aterrizar v2 | 12 nov | Usa el ID 2 anidado hasta 0.12 m; LAND a 0.12 m | No bajar a ciegas |
| v3 (`aterrizaje_logic_v3`) | 12–13 nov | Máquina de estados CENTRAR → BAJAR (0.35 m/s) → SEGUIR (0.40 m) → FINAL → LAND; LAND solo si error < 5 cm y vel. relativa < 0.25 m/s; si no, REENGANCHAR (sube y reintenta). Ganancias más altas cerca del pad (kp 2.5, kd 2.0, 10°). Observador de la aceleración del pad como feedforward | Con el pad moviéndose, v2 terminaba en LAND "a ciegas" |
| + anillo y detector rápido | 13 nov | Pose fusionada de hasta 10 marcadores; detector de una pasada (5–6 ms en vez de 12–23 ms) | Perder menos el pad entre 0.2 y 0.6 m sin bajar la frecuencia |
| v4 (`aterrizaje_logic_v4`) | 13 nov | Frenado de 0.35 a 0.20 m/s entre 0.30 y 0.15 m y fase TOQUE: baja él mismo a 0.20 m/s hasta apoyarse; LAND solo para desarmar | El contacto fue brusco (~0.57 m/s) |
| v6 (actual, **sin volar**) | 13 nov | kz 0.16 / kzd 0.15 debajo de 0.75 m; frena ~0.5 m antes; bajada final 0.18 m/s; toque 0.15 m/s | La respuesta vertical identificada es lenta (sección 4) |
| modo `registrar` (**sin volar**) | 13 nov | Vuelo de datos sobre la plataforma que oscila: hover 30 s + escalones de velocidad vertical + estimador senoidal de la altura del pad | Pasos previos para la plataforma con movimiento vertical |

Ganancias y límites de las versiones voladas:

| Parámetro | Lejos del pad | Cerca del pad (v3+) |
|---|---|---|
| kp horizontal | 2.0 s⁻² | 2.5 s⁻² (debajo de 0.48 m) |
| kd horizontal | 1.5 s⁻¹ | 2.0 s⁻¹ |
| Límite de inclinación | 7° | 10° |
| kz / kzd vertical | 0.10 / 0.05 | igual en v3–v4; 0.16 / 0.15 en v6 |
| Feedforward (v3+) | observador de 3er orden, ω = 8 rad/s, adelanto 0.3 s, máx. 0.8 m/s², solo cerca del pad | |

---

## 2. Vuelos analizados

| Archivo | Fecha | Script | Pad | Contenido |
|---|---|---|---|---|
| `V1_hover_1m` | 12 nov | hover_1m | quieto | Hover de 72.6 s a 1 m |
| `V2_aterrizaje_v1_pad_quieto` | 12 nov | v1 | quieto | Primer aterrizaje automático |
| `V3_aterrizaje_v2_pad_movido_a_mano` | 12 nov | v2 | movido a mano (sobre todo adelante–atrás) | 6 intentos |
| `V4_aterrizaje_v3_anillo` | 13 nov | v3 + anillo | quieto o casi | 1 intento |
| `V5_…toque_suave_a`, `V6_…toque_suave_b` | 13 nov | v4 + anillo | 1 casi quieto; resto movido a mano | 5 intentos |

Grabador del Pixhawk (50 Hz, todos los mensajes MAVLink): `sesion_051` cubre V1 y V2; `sesion_063` (parcial) cubre V6. Para V6, `t_mono` del grabador = `t` del script + 93.41 s.

**No incluido:** hay registros en el Pi que nunca se bajaron ni analizaron (`aterrizar_20261023_035511.csv`, 13 nov, vuelos con v3 a 0.40 m antes del anillo; y cualquier vuelo posterior, incluido el vuelo de registro de la plataforma oscilante, si se hizo). El Pi estaba apagado al armar este paquete.

---

## 3. Resultados

### 3.1 Hover a 1 m con el pad quieto (V1) [M]

| Métrica | Valor |
|---|---|
| Tiempo en GUIDED_NOGPS | 72.6 s, sin abortos |
| Error horizontal radial | mediana **6.6 cm**, p95 14.9 cm, máx. 32 cm (al entrar) |
| Dentro de 5 / 10 / 15 cm | 33 % / 79 % / 95 % |
| Sesgo | −3.1 cm adelante, −3.2 cm derecha (PD sin integral) |
| Altura (objetivo 1.0 m) | 1.014 m, sd **3.4 cm** |
| Comandos | sd ~1°, nunca saturaron |
| Detección | 100 % a 58.7 Hz |
| Vaivén horizontal dominante | periodo ~6 s |

Figura: `06_figuras/fig1_hover_1m.png`.

### 3.2 Aterrizajes: todos los intentos [M]

(`05_analisis/salidas/metricas_intentos.csv`; "error" = distancia horizontal entre el lente y el centro del pad.)

| Vuelo / intento | Script | Resultado | Duración | Error al entrar | Error mediano | Último error visto (altura) | Vel. cerca del contacto |
|---|---|---|---|---|---|---|---|
| V2 #1 | v1 | LAND | 12.1 s | 50 cm | 3.9 cm | 2.3 cm (0.12 m) | no medible¹ |
| V3 #1 | v2 | LAND² | 12.9 s | 28 cm | 6.6 cm | 4.5 cm (0.15 m) | no medible¹ |
| V3 #2 | v2 | aborto (pad perdido) | 9.2 s | 11 cm | 6.3 cm | 25 cm (0.68 m) | — |
| V3 #3 | v2 | LAND² | 12.9 s | 13 cm | 5.6 cm | 8.7 cm (0.18 m) | no medible¹ |
| V3 #4 | v2 | aborto (pad perdido) | 13.4 s | 22 cm | 7.3 cm | 9.0 cm (0.52 m) | — |
| V3 #5 | v2 | LAND² | 13.5 s | 26 cm | 5.5 cm | 12.7 cm (0.35 m) | no medible¹ |
| V3 #6 | v2 | LAND² | 17.7 s | 48 cm | 7.5 cm | 9.3 cm (0.26 m) | no medible¹ |
| V4 #1 | v3 + anillo | LAND | **6.9 s** | 32 cm | 5.2 cm | 2.8 cm (0.15 m) | **0.57 m/s** |
| V5 #1 | v4 + anillo | LAND | 9.8 s | 42 cm | 7.3 cm | 3.8 cm (0.11 m) | 0.40 m/s |
| V6 #1 | v4 + anillo | LAND | 15.3 s | 11 cm | 6.5 cm | 3.1 cm (0.09 m) | 0.35 m/s |
| V6 #2 | v4 + anillo | piloto tomó el mando | 60.5 s | 24 cm | 9.9 cm | 19 cm (0.53 m) | — |
| V6 #3 | v4 + anillo | LAND | 39.6 s | 26 cm | 7.4 cm | 3.2 cm (0.07 m); **posado a 2.1 cm** | 0.34 m/s |
| V6 #4 | v4 + anillo | aborto (pad perdido 2.5 s) | 35.4 s | 35 cm | 9.5 cm | 5.1 cm (0.22 m) | — |

¹ En v1–v2 el script pedía LAND a 0.12–0.15 m y el último tramo lo bajaba la Pixhawk a 0.5 m/s (`LAND_SPD_MS`) sin que la cámara lo viera.
² Los cuatro LAND de v2 se dispararon porque **el pad salió de la imagen** por debajo de 0.40 m, no por llegar centrado a 0.12 m. Es decir, el último tramo fue a ciegas.

"Vel. cerca del contacto" = mediana de la velocidad de bajada medida por la cámara con el lente entre 6 y 15 cm del pad, en la bajada final continua. Es una cota inferior: los últimos 1–2 cm no se ven. Figura: `fig5_velocidad_contacto.png`.

**Resumen:** 13 intentos; 9 terminaron en LAND y 4 en ALT_HOLD (3 abortos automáticos por pérdida del pad y 1 en que el piloto tomó el mando). En los 9 LAND, el último error visto fue de 2–13 cm. Solo en V6 #3 se midió la posición ya posado: 2.1 cm.

### 3.3 Detalle del aterrizaje con anillo (V4, v3) [M]

Entrada a 1.57 m y 42 cm descentrado. CENTRAR 1.2 s, BAJAR 3.6 s (hasta 0.47 m/s), SEGUIR 1.2 s a 0.42 m, FINAL 1.0 s. LAND pedido a 0.15 m con 3 cm de error y 0.06 m/s de velocidad relativa horizontal. 100 % de detección a 60 Hz, 5.2 marcadores en promedio (hasta 10 a media altura). Desarme 2.8 s después de LAND. Figura: `fig3_aterrizaje_anillo_v3.png`.

### 3.4 Qué mostraron los vuelos con el pad movido a mano (V3, V6) [M]

- **Velocidad relativa horizontal:** 0.22–0.29 m/s en promedio con el pad movido (0.09 m/s con el pad quieto); picos de 0.4–0.6 m/s. Los comandos llegaron al límite de 10°.
- **Criterio de "seguro" en SEGUIR (v4):** las tres condiciones juntas (error < 6 cm, vel. relativa < 0.15 m/s, altura ±12 cm) se cumplieron solo el **3–11 %** del tiempo; por separado: error < 6 cm 23–35 %, vel. < 0.15 m/s 29–39 %, altura 63–100 %. Por eso un intento pasó 49 s en SEGUIR sin decidirse.
- **Altura en SEGUIR:** objetivo 0.40 m, real 0.22–0.82 m (sd 9–14 cm, sesgo +5–8 cm). Con kz = 0.10 el script solo movió el thrust entre 0.43 y 0.55.
- **Marcadores a 0.40 m:** 3–4 en promedio; el anillo a 20 cm casi no entra en la imagen a esa altura, y el tramo final depende del ID 2.
- **Movimiento vertical del pad:** no se pudo separar del movimiento del dron con barómetro o EKF (ruido de 5–20 cm cerca del suelo; `VFR_HUD.alt` fijo sin GPS).

### 3.5 Contacto [M]

| Versión | Velocidad cerca del contacto | Comentario |
|---|---|---|
| v3 (LAND a 0.15 m) | 0.57 m/s (máx. 0.60) | Carlos lo describió como brusco |
| v4 (frenado + TOQUE a 0.20 m/s pedidos) | 0.34–0.40 m/s (máx. 0.41–0.48) | Mejoró, pero sigue arriba del criterio de 0.3 m/s |

El dron no obedece a tiempo la reducción de velocidad pedida (ver la sección 4). Figura: `fig4_toque_suave_v4.png`.

Tiempo de LAND a desarme: 2.5–4.0 s en todos los aterrizajes.

---

## 4. Identificación y simulación

### 4.1 Respuesta vertical del dron [M]

Ajuste de la velocidad vertical pedida contra la altura medida por la cámara en los 6 intentos de V4–V6 (tramos de 6 s): **retraso ≈ 0.3 s + primer orden con τ ≈ 0.8 s, ganancia ≈ 1** (rmse 0.17 m sobre tramos de 6 s; el modelo sin dinámica da 0.21 m). En bajadas sostenidas, la velocidad real fue el 66–95 % de la pedida. Causa probable: el moldeado de aceleración vertical de la Pixhawk (`WP_ACC_Z` = 1 m/s²) **[P]**. No se cambió ningún parámetro.

### 4.2 Respuesta de actitud [M]

- Objetivo de actitud de la Pixhawk → actitud medida: ~70 ms (0–90 ms) por correlación cruzada.
- Comando del script → actitud medida: 0.27 s (roll) y 0.34 s (pitch), incluido el moldeado `ATC_INPUT_TC` = 0.1 s.
- Ajuste retraso + primer orden en hover: roll 50 ms + 20 ms, pitch 100 ms + 0 ms; R² ≈ 0.6 (comandos de ±1°, confianza baja).

### 4.3 Presupuesto de latencia de la percepción [M]

| Etapa | Tiempo |
|---|---|
| Sensor → imagen en Python | 7.5–10 ms |
| Detección ArUco (detector rápido, 13 nov, con 7–10 marcadores) | 5–6 ms (antes 12–23 ms) |
| Pose fusionada (`PadPose`) | 1.6 ms |
| Frecuencia del lazo en vuelo | 56–60 Hz (17 ms por cuadro) |
| Script → objetivo de actitud en la Pixhawk | 0.10–0.15 s (incluye el moldeado de 0.1 s) |

La latencia "cámara → setpoint enviado" se estima en ~20–30 ms sumando las etapas **[E]**; no se midió de punta a punta con marcas de tiempo.

### 4.4 Simulación propia (`03_codigo/simulacion_y_pruebas/sim_aterrizaje.py`) [S]

Modelo sencillo (no es el SITL de Alberto): doble integrador horizontal con la respuesta de actitud medida, perturbación calibrada para dar ~5 cm de sd en hover como el real, respuesta vertical identificada (sección 4.1), cámara a 55 Hz con su campo de visión real y visibilidad de cada marcador. 30 corridas por caso.

| Pad | v4 (volado) | v6 (actual, sin volar) |
|---|---|---|
| Quieto | 28/30 aterrizajes; altura en SEGUIR 0.22–0.43 m; contacto 0.24 m/s (máx. 0.33) | **30/30**; altura 0.36–0.44 m; contacto **0.15 m/s** (máx. 0.28); error mediano 2.5 cm |
| ±10 cm a 0.2 Hz (horizontal) | 18/30; contacto 0.25 m/s | **24/30**; contacto 0.16 m/s; error mediano 4.6 cm |
| ±10 cm a 0.3 Hz (horizontal), 20 corridas | 1/20, con 20 cm de error | 1/20, con 14 cm de error |
| ±15 cm a 0.3 Hz (horizontal), 20 corridas | — | 0/20: casi nunca se declara seguro |

Con la versión anterior el simulador reproduce lo visto en vuelo (altura en SEGUIR cayendo a 0.22 m, contacto de 0.24–0.38 m/s), lo que da algo de confianza en el modelo. A ≥ 0.3 Hz, el retraso del dron (~0.3 s de actitud + lentitud vertical) hace que el error de seguimiento sea del orden de la amplitud del pad.

### 4.5 Otras pruebas [M/S]

- **Calibración del anillo** (652 cuadros): marcadores laterales a 207–212 mm del centro, esquinas a 292–304 mm, ID 2 en (−15, +15) mm; ruido 0.3–1.5 mm. Con imágenes sintéticas, la pose fusionada da 1–3 mm de error con varios marcadores y hasta 2–4 cm con un solo marcador de esquina visto desde muy abajo **[S]**.
- **Detector rápido:** mismas detecciones que el anterior entre 0.06 y 1.6 m en imágenes sintéticas, en un tercio del tiempo **[S]**; en vuelo, 100 % de detección a 60 Hz **[M]**.
- **Abortos por pérdida del marcador:** 2 pruebas en banco (11 nov, sin hélices) pasaron. En vuelo hubo 3 abortos automáticos correctos a ALT_HOLD por pad perdido (V3 #2, V3 #4, V6 #4). No se hizo la serie formal de 10 pruebas que pide M2.1.
- **Estimador de oscilación vertical (`osc_z.py`)** con una plataforma simulada de ±15 cm a 0.2–0.5 Hz: recupera frecuencia y amplitud; error de predicción de la altura a 0.5 s ≈ 5 cm rms **[S]**. **No se ha probado con datos reales.**

---

## 5. Criterios de aceptación del plan (SO2 y los de SO3 que dependen del control)

| Criterio (Project Plan Report) | Estado | Evidencia |
|---|---|---|
| M2.1: latencia cámara → setpoint ≤ 100 ms | Probablemente cumplido, **no medido de punta a punta** | ~20–30 ms sumando etapas (4.3) |
| M2.1: respuesta de mantener altura en 10/10 pérdidas forzadas del marcador (> 2 s), sin hélices | **Parcial** | 2 pruebas en banco + 3 abortos correctos en vuelo; falta la serie de 10 |
| M2.2: error RMS de altura ≤ 5 cm durante 60 s con la plataforma oscilando | **Pendiente** | Con el pad quieto: sd 3.4 cm en 72.6 s (V1). Con plataforma oscilando: sin datos todavía |
| M2.3 (opcional): ≥ 18/20 aterrizajes simulados con ≤ 5 cm | Parcial, en simulación propia | 30/30 con pad quieto, error mediano 2.5 cm, 93 % ≤ 5 cm (v6) [S] |
| SO3: ≥ 9/10 aterrizajes autónomos | **No cumplido aún** | 9 LAND de 13 intentos, la mayoría con el pad movido a mano; con plataforma real: sin datos |
| SO3: error de aterrizaje ≤ 5 cm | Indicios a favor, sin medición formal | Último error visto 2–4 cm en v3–v4; posado medido una vez: 2.1 cm |
| SO3: velocidad de contacto ≤ 0.3 m/s | **No cumplido** en vuelo | 0.34–0.40 m/s con v4; v6 predice 0.15 m/s [S] pero no se ha volado |

---

## 6. Limitaciones y riesgos conocidos

- **Nunca se ha volado con la plataforma real oscilando.** Todo lo "en movimiento" fue el pad movido a mano, sobre todo en horizontal.
- **Alimentación de la Raspberry Pi:** se apagó o reinició varias veces al armar, al despegar o al manipular el dron (bajo voltaje intermitente de la fuente de 5 V). Si se apaga en vuelo, la Pixhawk nivela y mantiene altura a los 3 s y el piloto retoma el control.
- **Batería desgastada** (10.0–10.6 V bajo carga), lo que cambia el empuje de hover entre vuelos.
- **Vibración:** z ~16–19 m/s² en hover tras remontar la Pixhawk (antes 25–33, con una subida descontrolada el 10-nov por mala estimación vertical).
- **PD sin integral:** deja un sesgo de ~3 cm.
- **Campo de visión:** el eje corto de la imagen apunta adelante–atrás (±0.36·altura); a 0.15 m de altura la cámara solo ve ±5 cm.
- **El estimador de la aceleración del pad (feedforward)** se voló en v3–v4 pero su efecto no se aisló en vuelo.
