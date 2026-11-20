# F450 – Entrega 4 para la simulación (12-nov-2026)

Dos vuelos reales con control por cámara: **hover a 1 m sobre el pad (72 s)** y **aterrizaje automático sobre el pad**. Esta entrega cierra varios pendientes de las entregas 1–3 y lista lo que sigue faltando.

Origen de cada dato: **[M]** medido hoy, **[P]** parámetro leído de la Pixhawk, **[C]** leído del código, **[E]** estimado.

## 1. Pendientes que se cierran

| Pendiente (entrega) | Resultado | Origen |
|---|---|---|
| Validar `cam_yaw = 180` en el real (E3 #1) | **Confirmado en vuelo.** Con 180 el dron converge al pad y se queda 72 s. | [M] alta |
| Altura del lente con el dron posado (E1 #2, `alt_patas_m`) | **0.057 m** del lente al pad, medido por la cámara con el ID 2 (391 px), dron apoyado en sus patas sobre el pad. | [M] alta (±3 mm) |
| Pad anidado (E1 #3) | ID 1 = 180 mm, ID 2 = 20 mm **dentro** del ID 1, a ~2 cm de su centro. El ID 1 se ve desde 0.36 m hacia arriba; el ID 2 desde ~1.1 m hasta el contacto. | [M] alta |
| Escala del `thrust` en GUIDED_NOGPS (E1 #7) | **WP_SPD_DN = 1.5 m/s.** Pidiendo −0.15 m/s (thrust 0.45) el dron bajó a **−0.145 m/s** (ajuste lineal de 1.55 a 0.12 m). | [M] alta |
| Vuelo estacionario con registro (E1 #5, parcial) | Hay 72 s de hover en GUIDED y 32 s en ALT_HOLD con el grabador a 50 Hz. Los comandos son pequeños (±1–3°), así que la identificación de actitud sigue siendo débil (sección 4). | [M] |
| Detección en vuelo (E3: 37–54 %) | **100 %** de los cuadros en el hover y 97 % en el aterrizaje, a 58.7 Hz. La cifra anterior ya no aplica. | [M] alta |

## 2. Vuelo 1: hover a 1 m (`hover_1m.py --fly --alt 1.0 --max-over 0.6 --kz 0.10`)

### 2.1 Ganancias usadas

| Parámetro | Valor | Significado |
|---|---|---|
| `kp` | 2.0 1/s² | aceleración pedida por metro de error; ≈ 1.2° por cada 10 cm |
| `kd` | 1.5 1/s | ≈ 0.9° por cada 10 cm/s; derivada filtrada con `d_alpha` 0.3 |
| `max_deg` | 7° | límite de roll/pitch |
| `kz` | 0.10 | thrust por metro de error de altura (≈ 0.3 m/s por metro bajando, 0.5 subiendo) |
| `kzd` | 0.05 | thrust por m/s de velocidad vertical |
| `max_dthrust` | 0.12 | thrust entre 0.38 y 0.62 |
| `cam_yaw` | 180° | orientación de la cámara |
| Integral | no hay | PD puro |

Ley de control **[C]**: `a = kp·e + kd·de/dt` (m/s²); `pitch = −atan(a_adelante/g)`, `roll = atan(a_derecha·cos(pitch)/g)`; el error `e` se corrige por la inclinación del dron (`cam_to_level`). Código en `codigo/pdff.py` y `codigo/hover_1m.py`.

### 2.2 Resultado (72.6 s en GUIDED_NOGPS, sin abortos) — todo [M]

| Medida | Valor |
|---|---|
| Error horizontal radial | mediana **6.6 cm**, media 7.3 cm, p95 14.9 cm, máximo 32 cm |
| Tiempo dentro de 5 / 10 / 15 / 20 cm | 33 % / 79 % / 95 % / 98.5 % |
| Error adelante | media −3.1 cm, sd 5.7 cm |
| Error derecha | media −3.2 cm, sd 4.8 cm |
| Altura (lente–pad) | 1.014 m, sd 3.4 cm (0.90–1.09) |
| Velocidad vertical | sd 3 cm/s |
| Comando roll / pitch | sd 0.78° / 0.99°; máximo 5.2° / 3.4°; nunca saturó |
| Vaivén dominante en X-Y | periodo ≈ 6 s (0.15–0.17 Hz) |
| Vaivén dominante en altura | periodo ≈ 24 s |
| Marcador usado | ID 1 el 100 % del tiempo |

El sesgo de −3 cm en ambos ejes es el error estacionario del PD sin integral (trim del dron o viento del propio laboratorio).

### 2.3 Hover: empuje y batería — [M], sesión 051 del grabador

| Dato | Hover 1 m | Bajada (aterrizaje) |
|---|---|---|
| PWM medio SERVO1..4 | 1739 / 1740 / 1669 / 1701 (promedio **1712**) | 1722 / 1716 / 1746 / 1779 (promedio 1740) |
| `VFR_HUD.throttle` | 47.9 % | 51.4 % |
| Corriente | 11.1 A (máx 11.6) | 11.4 A (máx 11.8) |
| Batería bajo carga | 10.54 V (mín 10.38) | 10.04 V (mín 10.01) |
| Vibración x / y / z (media) | 14.9 / 7.7 / 15.9 m/s², z máx 27.5 | 11.4 / 6.9 / 15.3, z máx 21.0 |
| Clipping | 0 | 0 |

`MOT_THST_HOVER` aprendido bajó de 0.569 a **0.525** [P]. Es el único cambio de parámetros respecto al 11-nov, aparte de calibraciones automáticas del giroscopio y la presión de suelo (`parametros/cambios_vs_11nov.txt`).

La batería 3S estuvo en 10.0–10.5 V bajo carga: está descargada o gastada. El PWM de hover sube ~30 µs entre un vuelo y otro por eso.

## 3. Vuelo 2: aterrizaje automático (`aterrizar.py --fly --v-bajada 0.15`)

### 3.1 Lógica [C]

1. **CENTRAR:** 2 s manteniendo la altura de entrada.
2. **BAJAR:** referencia de altura que baja a 0.15 m/s, solo mientras el error radial sea menor que `min(0.12, max(0.04, 0.25·altura))`. Si se descentra, deja de bajar.
   `thrust = 0.5 + v_ref/(2·WP_SPD_DN) + kz·(alt_ref − alt) − kzd·(vz − v_ref)`.
3. **LAND:** con el lente a ≤ 0.12 m del pad (patas a ~6 cm), o si pierde el pad por debajo de 0.40 m, cambia a modo LAND. La Pixhawk baja a `LAND_SPD_MS` = 0.5 m/s, detecta el suelo y desarma.

El control X-Y y las ganancias son los mismos del hover.

### 3.2 Resultado — todo [M]

| Fase | Tiempo | Qué pasó |
|---|---|---|
| Entrada | t = 0 | a 1.57 m de altura y **47 cm** descentrado (−0.43 adelante, +0.26 derecha) |
| CENTRAR | 0–2 s | el error bajó de 47 cm a ~6 cm en 2 s; comando máximo ~3° |
| BAJAR | 2–12.1 s | de 1.55 a 0.12 m a −0.145 m/s; error radial medio 2–7 cm, máximo 8 cm |
| Relevo ID 1 → ID 2 | a 0.357 m | sin salto apreciable: el error cambió menos de 1 cm entre cuadros |
| LAND | 12.1 s | último error visto: 0 cm adelante, −1 a +2 cm derecha, a 0.11 m |
| Contacto y desarme | 3.6 s después (2.5 s según HEARTBEAT) | inclinación máxima durante LAND: 3.7° pitch, 1.4° roll |

PWM promedio durante LAND, cada 0.5 s: 1745 → 1679 → 1469 → 1252 → 1239 → 1239 → 1162.

No se pudo medir la posición final ya posado: a 0.057 m la cámara solo ve ±2 cm y el ID 2 quedó fuera de la imagen. Por el último dato visto, el aterrizaje quedó a pocos centímetros del centro. **[E]**, media.

## 4. Respuesta de actitud (objetivo de la Pixhawk → actitud medida)

Ajuste de retraso puro + primer orden entre `ATTITUDE_TARGET` y `ATTITUDE` durante los 72 s de hover (script `analisis/an_vuelo_12nov.py`):

| Eje | Retraso | τ | Ganancia | R² |
|---|---|---|---|---|
| Roll | 50 ms | 20 ms | 0.87 | 0.64 |
| Pitch | 100 ms | 0 ms | 0.77 | 0.63 |

**Confianza baja.** Los comandos fueron de ±1° y la vibración mete un ruido del mismo orden, por eso R² ≈ 0.6. Sirve como orden de magnitud y es coherente con los ~70 ms de la entrega 3. `ATTITUDE_TARGET` ya es el objetivo moldeado por la Pixhawk (`ATC_INPUT_TC` = 0.10 s); entre el comando del script y la actitud medida el retraso total por correlación cruzada es de **0.27 s (roll) y 0.34 s (pitch)**. **[M]**, media.

## 5. JSON actualizado para `config_dron.json`

```json
{
  "camara": {
    "ancho": 1280, "alto": 800, "fps_medido_lazo": 58.7,
    "calibracion": "calib.npz",
    "arriba_imagen": "atras",
    "cam_yaw_deg": 180,
    "_nota_orientacion": "confirmado en vuelo el 12-nov (hover de 72 s y aterrizaje)",
    "t_cam_m": "PENDIENTE"
  },
  "dron": {
    "alt_lente_posado_m": 0.057,
    "masa_kg": "PENDIENTE",
    "mot_thst_hover": 0.525,
    "pwm_hover_us": 1712,
    "corriente_hover_a": 11.1
  },
  "pad": {
    "lado_grande_m": 0.18,
    "lado_chico_m": 0.02,
    "anidado": true,
    "id_grande_visible_desde_m": 0.36,
    "id_chico_visible_hasta_m": 1.1,
    "_nota_centro_chico": "el ID 2 esta ~2 cm del centro del ID 1; el script aprende el desplazamiento cuando ve los dos",
    "preferir": "grande"
  },
  "control_xy": {"kp": 2.0, "kd": 1.5, "d_alpha": 0.3, "max_deg": 7.0, "integral": false},
  "control_z": {"kz": 0.10, "kzd": 0.05, "max_dthrust": 0.12, "wp_spd_dn_ms": 1.5, "wp_spd_up_ms": 2.5},
  "aterrizaje": {"v_bajada_ms": 0.15, "hold_s": 2.0, "radio_ok_m": "min(0.12, max(0.04, 0.25*alt))",
                 "alt_land_m": 0.12, "alt_ciego_m": 0.40, "land_spd_ms": 0.5},
  "deteccion_en_vuelo": {"fraccion_cuadros_guided": [0.97, 1.0]},
  "retraso": {"comando_script_a_actitud_s": [0.27, 0.34], "objetivo_fc_a_actitud_s": [0.05, 0.10]}
}
```

## 6. Para comparar con el SITL

1. **Hover:** con kp 2.0 / kd 1.5 el real da error radial mediano de 6.6 cm, vaivén de ~6 s y sesgo de ~3 cm por eje. Si el SITL sale mucho mejor, falta ruido o perturbación; si oscila más rápido, falta retraso.
2. **Detección:** ya no hace falta descartar 50 % de los cuadros; usar 97–100 % a 58.7 Hz.
3. **Retraso total** del comando a la actitud: 0.27–0.34 s.
4. **Aterrizaje:** entrada con 47 cm de error, centrado en 2 s, bajada de 1.43 m en 10 s, error menor a 8 cm durante la bajada.
5. **Empuje:** hover a 0.525 de empuje con 10.5 V. Con batería llena el valor será menor.
6. **Plataforma en movimiento:** todo lo de hoy es con el pad quieto. El pad moviéndose (30 cm, 0.2–0.5 Hz) no se ha probado; con un vaivén propio de 0.16 Hz y 0.3 s de retraso, el PD solo no va a seguirlo sin feedforward.

## 7. Lo que sigue faltando

| # | Dato | Quién / cómo |
|---|---|---|
| 1 | **Masa del dron** | Báscula, con batería, Pi y cámara. |
| 2 | **`t_cam_m`**: posición del lente respecto al centro de la Pixhawk [adelante, derecha, abajo] | Cinta métrica, ±5 mm. Hoy solo se sabe que el lente queda a 0.057 m del piso. |
| 3 | Altura del centro de la Pixhawk sobre el piso | Cinta métrica, dron posado. |
| 4 | Vuelo de identificación de actitud | ALT_HOLD, toques bruscos de roll y pitch de 10–15°, 1–2 min, con el grabador. Los vuelos de hoy no excitan lo suficiente. |
| 5 | Prueba con la plataforma en movimiento | Hover y aterrizaje con el pad oscilando; registrar la posición de la plataforma. |
| 6 | Código del Arduino de la plataforma y su perfil de movimiento real | Pedírselo a Francisco. |
| 7 | Logs .bin de la Pixhawk de hoy | Sacar la microSD; por MAVLink bajan a ~32 KB/s. |
| 8 | Fotos del montaje (cámara, Pixhawk, pad con regla) | Tomarlas. |
| 9 | Failsafe del receptor y alimentación de la Pi | La Pi se apagó otra vez hoy ~3 s después de armar en un intento anterior. |
| 10 | Hélice o motor D | Intercambiar hélices D↔B y repetir la prueba de vibración. |

## 8. Archivos

| Archivo | Contenido |
|---|---|
| `vuelos/hover_20261023_031930.csv` | Registro del script en el hover (58.7 Hz): error, altura, comandos, actitud, modo, batería |
| `vuelos/aterrizar_20261023_033458.csv` | Registro del script en el aterrizaje; incluye `alt_ref` y `fase` |
| `vuelos/sesion_051.tgz` | Grabador a 50 Hz con los dos vuelos (ATTITUDE, ATTITUDE_TARGET, SERVO_OUTPUT_RAW, RC, VIBRATION, etc.). Hover en t_mono 288.7–360.4 s; aterrizaje en 1304.6–1319.3 s |
| `codigo/` | `hover_1m.py`, `aterrizar.py`, `pdff.py`, `fc.py`, `pad_aruco.py` y los lanzadores |
| `parametros/f450_20261112.param` | Los 992 parámetros de hoy |
| `parametros/cambios_vs_11nov.txt` | Diferencias con el 11-nov |
| `analisis/an_vuelo_12nov.py` y `salida_an_vuelo_12nov.txt` | Análisis de la sesión del grabador |

Las fechas en los nombres de archivo son del reloj de la Pi, que no tiene NTP; los vuelos son del 12-nov-2026.
