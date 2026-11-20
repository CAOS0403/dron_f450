# F450 real (3): recalibración, vuelos y datos para la simulación

**Fecha:** 2026-11-10 y 2026-11-11. **Preparado por:** Carlos Ortiz.

**Cómo se reunió:**
- Lecturas por MAVLink desde la Pi (`udpin:127.0.0.1:14551/14552`).
- El grabador de vuelo a 50 Hz (`grabador_vuelo`).
- Los registros del script `hover_1m.py`.
- Vuelos reales con hélices, piloteados por Carlos.

**Reloj:** la Pi no tiene NTP. Sus archivos dicen 22–23-oct; la hora real es 10–11-nov.

**Etiquetas de origen:**
- **[P]** leído del Pixhawk.
- **[A]** de un archivo.
- **[M]** medido.
- **[E]** estimado o inferido.

**Confianza:** alta, media o baja.

---

## 0. Lo más importante (léelo primero)

| # | Hallazgo | Para la simulación |
|---|---|---|
| 1 | **La cámara está girada 180°** respecto a la nariz: arriba de la imagen = **cola**. Medido en vuelo (sección 6.2). Con 0° el control empujaba el dron **lejos** del pad. | `arriba_imagen = "atras"`, `cam_yaw = 180` |
| 2 | **Vibraciones:** con la Pixhawk montada rígida, la vibración Z en vuelo era de 25–33 m/s², con 63 clipping. El EKF creyó que el dron caía y ALT_HOLD/GUIDED **salió disparado hacia arriba**. Se arregló remontando la Pixhawk sobre espuma: Z 16–19, clipping 0–1. | Si simulas el EKF, este fallo existe en el real con montaje rígido |
| 3 | **ALT_HOLD funciona:** mantiene la altura con ±12–19 cm (23–38 cm pico a pico en 8–40 s). | Referencia para el ruido vertical |
| 4 | **`MOT_THST_HOVER` aprendido = 0.569.** El PWM de hover es ~1740 µs (72 % del rango). El dron va con poco margen de empuje. | Empuje de hover del modelo |
| 5 | **Comunicación Pi → Pixhawk:** la Pixhawk sigue `SET_ATTITUDE_TARGET` con **~0.1–0.15 s** de retraso. El objetivo de actitud → actitud medida tarda **~70 ms** (0–90 ms). | Retraso total del lazo |
| 6 | **Detección del pad en vuelo:** solo en el **40–55 % de los cuadros** en GUIDED (en tierra, ~80–100 %). La cámara corre a 58.8 Hz. | Simular pérdidas de detección |
| 7 | **El pitch del radio estaba invertido** (`RC2_REVERSED=1`). Solo afecta al vuelo manual. | — |

---

## 1. Parámetros del Pixhawk

- **Archivo:** `parametros/f450_20261111.param` (992 parámetros, formato MAVProxy). Firmware ArduCopter **4.7.1**, sin cambios. **[P]**, alta.
- **Cambios contra la entrega 1 (3-nov):** `parametros/cambios_vs_3nov.txt` (56 parámetros).
- **Respaldos de cada cambio** (valor anterior, en JSON): `parametros/respaldos_de_cambios/`.

Los que importan para el modelo:

| Parámetro | 3-nov | 11-nov | Por qué cambió |
|---|---|---|---|
| FRAME_TYPE | 1 (X) | **18 (BetaFlight X Reversed, hélices hacia afuera)** | Para que la nariz quede en los brazos rojos (la flecha de la Pixhawk), sin girar la placa |
| SERVO1..4_FUNCTION | 33/34/35/36 | **36/33/35/34** | Mapeo de salidas a motores para el frame 18 |
| AHRS_ORIENTATION | 0 | 0 | Sin cambio: la flecha de la Pixhawk es la nariz |
| MOT_THST_HOVER | 0.6875 (nunca aprendido) | **0.569 (aprendido en vuelo)** | MOT_HOVER_LEARN=2 |
| BATT_MONITOR | 0 | **4** (voltaje y corriente), BATT_CAPACITY 2200 | Medir la batería |
| FS_THR_ENABLE | 0 | **3** (aterrizar si se pierde el radio) | Seguridad. **El failsafe del receptor no se ha comprobado.** |
| FLTMODE1..6 | todos STABILIZE | **1 = STABILIZE, 2–5 = ALT_HOLD, 6 = GUIDED_NOGPS** | Perilla CH5: izquierda / centro ancho / derecha |
| RC2_REVERSED | 0 | **1** | El pitch del radio estaba invertido |
| RC6_OPTION | 0 | **153** (armar/desarmar con la perilla CH6) | El yaw no llegaba a la esquina para armar con el stick |
| SERIAL2_BAUD | 57 | **921** | La Pi ↔ Pixhawk pasó de USB a UART (TELEM2 ↔ GPIO14/15) |
| COMPASS_OFS / DIA / ODI | — | Recalibrados (fitness 10.5) | |
| INS_ACCOFFS, AHRS_TRIM | — | Recalibrados tras remontar (trim ~0.1–0.2°) | |

Sin cambios y relevantes:
- **Guiado:** GUID_OPTIONS=0, GUID_TIMEOUT=3 s, WP_SPD_UP=2.5 m/s, WP_SPD_DN=1.5 m/s.
- **Actitud:** ATC_INPUT_TC=0.1; ATC_ANG_RLL/PIT_P=4.5; ATC_RAT_RLL/PIT P/I/D = 0.135/0.135/0.0036; ATC_RAT_YAW P/I = 0.18/0.018.
- **Control vertical:** PSC_D_VEL_P=5, PSC_D_ACC_P/I=0.05/0.1.
- **Filtros:** INS_GYRO/ACCEL_FILTER=20 Hz, sin notch.
- **Motores:** MOT_PWM_MIN/MAX=1017/2021, MOT_SPIN_ARM/MIN = 0.10/0.15, MOT_THST_EXPO=0.65.

**[P]**, alta.

## 2. Frame, motores y orientación

- **Nariz** = brazos **rojos** = flecha de la Pixhawk. **[M]**, alta.
- **Prueba de motores** (MAV_CMD_DO_MOTOR_TEST, orden A–D), confirmada a la vista el 11-nov tras reconectar todo. **[M]**, alta.

| Prueba | Salida | Posición | Giro (visto desde arriba) |
|---|---|---|---|
| A | SERVO4 (motor 2 BF) | brazo rojo, lejano | CW |
| B | SERVO2 | brazo blanco, lejano | CCW |
| C | SERVO3 | brazo blanco, cercano | CW |
| D | SERVO1 | brazo rojo, cercano | CCW |

"Lejano" y "cercano" son respecto al lado del cable Ethernet de la Pi.

- **Prueba de reacción** del 9-nov (sin hélices, armado): al inclinar a mano, el lado bajo acelera en los 3 ejes. **[M]**, alta.
- **Montaje de la Pixhawk:** el 11-nov se remontó sobre espuma. Antes estaba ~4° inclinada en roll; ahora está casi plana (AHRS_TRIM_X −0.11°, Y +0.21°). **[P]**, alta.

## 3. Vibraciones (de hecho, la causa del primer fallo)

| Condición | Vib X | Vib Y | Vib Z (media / p95 / máx.) | Clipping | Origen |
|---|---|---|---|---|---|
| Reposo | 0.05 | 0.05 | 0.05 | 0 | [M] |
| **Vuelo, montaje rígido** (10-nov, sesión 040) | 10–17 | 10–15 | **25–33** / — / — | **+63** | [M] |
| Vuelo, sobre espuma (11-nov, sesión 042) | 10–11 | 8 | **16–18** / 25–27 / 32–36 | +9, +11 | [M] |
| ALT_HOLD sobre espuma (sesión 043) | — | — | 18–19 / 25–27 / — | 0–1 | [M] |
| Banco, un motor al 50 % con hélice, dron sujeto | 1.0–2.1 | 1.0–2.5 | A 2.4 · B 0.9 · C 1.7 · **D 4.6** | 0 | [M] |

**Qué pasó con montaje rígido** (sesión 040; script `hover_20261023_005047.csv`):
- Al entrar a GUIDED a 1.1 m, el dron subió hasta **2.7 m en 1.4 s**.
- `VFR_HUD.climb` del EKF marcaba **−1 a −6 m/s** (bajando), mientras la cámara medía **+1 a +2.4 m/s** (subiendo). La altura del EKF se quedó fija.
- El script pedía bajar (`thrust` 0.38) todo el tiempo. El barómetro sí vio la subida (0.28 hPa ≈ 2.3 m).
- Es el fallo clásico de ArduPilot por vibración alta en los modos con control de altura. **[M]**, alta.

Otros datos:
- **El motor D** es el que más vibra en banco; falta saber si es la hélice o el motor.
- **El desbalance de la diagonal** (SERVO1+2 contra 3+4) bajó de **~150 µs a 18 µs** después de recalibrar ESC y remontar. **[M]**, alta.

## 4. Hover, empuje y batería

| Dato | Valor | Origen / confianza |
|---|---|---|
| PWM medio de los motores en hover | **1740–1750 µs** (fracción 0.72 entre MIN y MAX) | [M] alta |
| `VFR_HUD.throttle` en hover | 46–47 % | [M] alta |
| MOT_THST_HOVER aprendido | **0.569** (11-nov, tras ALT_HOLD; antes 0.539) | [P] alta |
| Corriente en hover | 10–11 A (picos de 14 A) | [M] media (sensor del módulo de potencia, sin calibrar) |
| Caída de la batería 3S 2200 mAh | 11.7 → **10.2 V** con 10–14 A | [M] alta. La batería parece gastada. |
| Masa del dron | **PENDIENTE** (pesarlo con batería, Pi y cámara) | — |

## 5. Altura y control vertical

- **ALT_HOLD** (sesión 043): en tramos de 7.5, 13.7 y 40 s, la altura del barómetro (suavizada a 1 s) varió 27, 23 y 38 cm de pico a pico. El `climb` del EKF tuvo mediana ~0 y p5/p95 de ±0.08 m/s. **[M]**, alta.
- **GUIDED_NOGPS:** con GUID_OPTIONS=0, `thrust` es velocidad vertical: (thrust − 0.5)·2·WP_SPD_UP para subir (2.5 m/s) y WP_SPD_DN para bajar (1.5 m/s). El script limita `thrust` a 0.5 ± 0.12, es decir **+0.6 / −0.36 m/s**. **[P]** alta para los parámetros; el mapeo es el de `GCS_MAVLink_Copter.cpp` **[E]**, media.
- **Cámara contra barómetro:** la altura de la cámara (distancia al pad) tiene ruido de ~1 cm en quieto. Un salto de más de 30 cm entre cuadros se descarta.

## 6. Cámara y pad

### 6.1 Calibración
- **Sin cambios desde el 3-nov:** `calibracion_camara/calib.npz` (mismo md5). RMS 0.121 px; fx 1125.7, fy 1127.6, cx 620.7, cy 441.7, a 1280×800. **[A]**, alta.
- **Campo de visión:** ±29.6° en el eje largo (1280 px) y ±19.5° en el corto (800 px). A 1 m eso es **±0.57 m** de lado a lado y solo **±0.35 m** hacia adelante y atrás, porque el eje corto de la imagen va a lo largo del dron. **[E]**, alta.
- **Lazo de la cámara en vuelo:** **58.8 Hz** (p95 del dt: 19–25 ms). **[M]**, alta.

### 6.2 Orientación: `cam_yaw = 180` (arriba de la imagen = cola)
Método:
- Si la cámara está bien orientada, la posición del pad compensada por la inclinación **no debe cambiar** cuando el dron se inclina.
- Ajusté la pendiente "cambio del error cuadro a cuadro" contra "cambio del ángulo" en todo el tiempo de vuelo con marcador (1200–2500 cuadros por vuelo), probando las 4 orientaciones posibles.

| Vuelo (CSV del script) | cam_yaw 0 (usado) | 90 | **180** | 270 |
|---|---|---|---|---|
| `hover_20261023_023005` | pitch +2.16 / roll −2.09 m/rad | +1.27 / −1.18 | **+0.21 / −0.24** | +1.10 / −1.15 |
| `hover_20261023_023510` | +2.88 / −3.02 (r 0.84/0.88) | +1.04 / −1.76 | **−0.22 / +0.10** | +1.62 / −1.17 |
| `hover_20261023_021208` | +1.86 / −2.68 | +1.31 / −1.48 | **+0.66 / +0.06** | +1.21 / −1.14 |

Con 0° la pendiente es ≈ 2 × la altura: es lo que pasa cuando la cámara está volteada. Con 180° la pendiente se anula. **[M]**, alta.

**Ojo:** el 11-nov, después de remontar, se eligió 0° mirando la flecha "NARIZ" en el video. Esa revisión visual **falló**; el criterio fiable es el de la tabla o la prueba de mover el pad 25 cm (ADELANTE/DERECHA). Antes de remontar era 270°.

**Consecuencia en los vuelos con 0°:** el script inclinaba el dron hacia el pad, pero el pad parecía alejarse aún más, así que pedía todavía más inclinación. Se ve en los registros: el error crece de 0.3 a 0.7 m con el comando saturado en 7°.

### 6.3 Pad
- **ID 1 = 180 mm** e **ID 2 = 20 mm**, según la hoja impresa. El ID 2 está **anidado dentro de una celda del ID 1**, a ~2 cm del centro del ID 1. **[A]**, alta para los lados; **[M]**, media para el desplazamiento.
- **Problema:** el borde negro del ID 2 mancha una celda del ID 1, y `detectMarkers` descarta el ID 1. Se resuelve en `codigo/aruco/pad_aruco.py` con 3 pasadas: (1) normal; (2) tapar el ID 2 y volver a buscar; (3) leer los candidatos grandes rechazados tolerando 2 celdas malas. Probado: esquinas exactas al píxel, y sigue funcionando con la imagen reducida 2× y 3×. **[M]**, alta.
- **Detección en vuelo** (con el dron armado): 19–52 % de los cuadros. En GUIDED, 37–54 %. En banco quieto, 80–100 %. Hipótesis: barrido por movimiento con la exposición automática (6–15 ms) y vibración. **[E]**, media. **Conviene simular estas pérdidas.**

## 7. Comunicación y respuesta de actitud

- **Enlace:** Pi ↔ Pixhawk por UART a 921600 → MAVProxy → UDP 14551 (scripts), 14552 (lecturas), 14553 (grabador) y 14550 (estaciones de tierra).
- **El script → objetivo de la Pixhawk:** en el vuelo del 10-nov, `ATTITUDE_TARGET` siguió los roll/pitch del script con **~0.1–0.15 s** de retraso (incluye el moldeado ATC_INPUT_TC=0.1). **[M]**, alta.
- **Objetivo → actitud medida** (sesión 045, 9 ejes en tramos de GUIDED de 2.5–3.1 s): retraso por correlación cruzada de **0–90 ms (mediana 70 ms)**. La amplitud medida es 0.8–1.9 veces la del objetivo. Esa amplitud está inflada por el ruido de los comandos con kd 1.5 y la detección intermitente; no es la respuesta limpia de la planta. **[M]** media.
- **Falta el vuelo de identificación:** escalones limpios de roll y pitch en ALT_HOLD. **PENDIENTE**.

## 8. Script de control `hover_1m.py` (en `codigo/mav/`)

- **Lazo:** cámara → `pad_aruco` → solvePnP → `cam_to_level`, que compensa roll y pitch → PD (`pdff.py`) → roll/pitch. La altura se controla con `thrust` como velocidad vertical. Se manda solo en GUIDED_NOGPS.
- **Ganancias actuales:** kp 2.0 1/s², kd 1.5 1/s, máximo 7°, kz 0.10 (en vuelo), kzd 0.05, ±0.12 de thrust. **Sin integral** (Carlos pidió quitarla). Con 1.0/0.8/4° (los primeros intentos) era demasiado suave. Con 2.0/1.5 y la detección intermitente, el comando es muy ruidoso: brinca de −7° a +3° en 0.2 s.
- **Aborto automático a ALT_HOLD:** marcador no visible al entrar, o altura fuera de [0.3, alt+max_over]; altura > alt+0.5/0.6; subida > 0.6 m/s durante 0.4 s; inclinación > 15°; marcador perdido > 1.5 s; telemetría de actitud > 0.5 s vieja; batería < 9 V. Para reintentar: perilla al centro y otra vez a la derecha. **Probado en banco**; en vuelo abortó correctamente varias veces.
- **El ID 2 se corrige al centro del ID 1** con un desplazamiento que el script aprende cuando ve los dos.
- **Atajo:** `codigo/mav/hover.sh start|seco|ver|estado|stop`.

## 9. Índice de vuelos (`vuelos/grabador_y_hover.tgz`)

El archivo contiene:
- Del grabador a 50 Hz: `sesion_NNN/` con ATTITUDE, ATTITUDE_TARGET, SERVO_OUTPUT_RAW, RC_CHANNELS, VFR_HUD, SCALED_PRESSURE, VIBRATION, SCALED_IMU, RAW_IMU, SYS_STATUS, BATTERY_STATUS, EKF_STATUS_REPORT, HEARTBEAT, STATUSTEXT, `eventos.csv` (armado y modos) y `parametros.json`.
- Del script: `hover_*.csv`, uno por corrida, con t, id, e_fwd, e_right, alt, vz_up, roll_cmd, pitch_cmd, thrust, roll, pitch, mode, armed, sending y bat_v.

| Grabador | Script | Qué pasó | cam_yaw |
|---|---|---|---|
| sesion_040 | `hover_20261023_005047.csv` | **Ascenso por vibración** (sección 3). Montaje rígido. | 270 |
| sesion_042 | — | STABILIZE, 84 s + 32 s, ya sobre espuma. Medición de vibración y hover. | — |
| sesion_043 | — | **ALT_HOLD** correcto (sección 5). | — |
| sesion_044 | `hover_20261023_020607.csv` | Banco: prueba de aborto 2 (sin hélices, desarmado). | 0 |
| sesion_045 | `hover_20261023_021208.csv` | GUIDED a 1.0 m. Comandos suaves (kp 1); el pad se salió en 1.1 s. | **0 (mal)** |
| sesion_045 | `hover_20261023_022402.csv` | Abortó al entrar: estaba a 1.63 m, fuera del rango. | 0 |
| sesion_045 | `hover_20261023_023005.csv` | GUIDED con kp 2, kd 1.5; el error creció de 0.3 a 0.7 m. | **0 (mal)** |
| sesion_045 | `hover_20261023_023510.csv` | 3 entradas a GUIDED; mismo efecto. | **0 (mal)** |

Columnas comunes del grabador: `tb_ms`, el reloj de la Pixhawk. Úsala para alinear.

**Logs .bin de la Pixhawk:** hay 215 en la SD (los de hoy son ~202–215, de 2–30 MB). Por MAVLink bajan a ~32 KB/s, más de 1.5 h. **Se sacarán con la microSD.** Solo va `bin/214.bin` como muestra.

## 10. JSON actualizado para `config_dron.json`

```json
{
  "camara": {
    "ancho": 1280, "alto": 800, "fps_medido_lazo": 58.8,
    "calibracion": "calib.npz",
    "arriba_imagen": "atras",
    "cam_yaw_deg": 180,
    "_nota_orientacion": "medido en vuelo 11-nov (sección 6.2). Antes de remontar era 270.",
    "t_cam_m": "PENDIENTE"
  },
  "dron": {
    "alt_patas_m": "PENDIENTE",
    "masa_kg": "PENDIENTE",
    "mot_thst_hover": 0.569,
    "pwm_hover_us": 1745
  },
  "pad": {
    "lado_grande_m": 0.18,
    "lado_chico_m": 0.02,
    "anidado": true,
    "_nota_centro_chico": "el ID 2 esta ~2 cm del centro del ID 1; hover_1m.py aprende el desplazamiento en vuelo",
    "preferir": "grande"
  },
  "mavlink": {
    "enlace_fisico": "UART TELEM2 <-> GPIO14/15 a 921600 (MAVProxy --master=/dev/ttyAMA0)",
    "url_scripts": "udpin:127.0.0.1:14551",
    "url_lecturas": "udpin:127.0.0.1:14552",
    "url_grabador": "udpin:127.0.0.1:14553"
  },
  "deteccion_en_vuelo": {"fraccion_cuadros_guided": [0.37, 0.54], "fraccion_banco": [0.8, 1.0]}
}
```

## 11. Sugerencias para el SITL / Gazebo

1. **Orientación de la cámara:** en el modelo con cámara hacia abajo, poner arriba de la imagen hacia la **cola**, como en el real, para que el código sea el mismo.
2. **Pérdidas de detección:** descartar al azar ~50 % de los cuadros en vuelo, y meter el ruido de 1–2 cm en la posición del pad.
3. **Retraso:** ~70 ms del objetivo a la actitud, más ~17 ms de la cámara (58.8 Hz).
4. **Empuje:** el hover a ~0.57 de empuje (72 % del PWM) deja poco margen. Usar la masa real cuando se pese.
5. **Probar en SITL antes que en el real:** (a) con cam_yaw 180, que el pad deje de moverse al inclinar (la pendiente de la sección 6.2 ≈ 0); (b) ganancias PD con 50 % de cuadros perdidos. Valores candidatos: kp 1.5–2.0 y kd 1.0–1.5, con más filtro en la derivada (`d_alpha` de 0.3 a ~0.15).
6. **Opcional:** simular la vibración (ruido en el acelerómetro Z de ~18 m/s² RMS en vuelo) para ver cómo responde el EKF.

## 12. PENDIENTES

| # | Dato | Cómo |
|---|---|---|
| 1 | **Validar `cam_yaw = 180` en el real** | Prueba en seco: pad 25 cm hacia los brazos rojos → "ADELANTE"; pad 25 cm a la derecha (vista desde atrás) → "DERECHA". Luego un vuelo corto en GUIDED. |
| 2 | Logs .bin de hoy | Sacar la microSD de la Pixhawk y copiar `APM/LOGS/` (o `LOGS/`) 202–215. |
| 3 | Masa del dron | Báscula, con batería, Pi y cámara. |
| 4 | `t_cam_m`, `alt_patas_m` | Cinta métrica (ver la entrega 1, pendientes 1–2). |
| 5 | Vuelo de identificación de actitud | ALT_HOLD, toques bruscos de roll y pitch, 1–2 min, con el grabador encendido. |
| 6 | Hélice o motor D | Intercambiar las hélices D↔B y repetir `vibe_motor.py 50 3`. |
| 7 | Failsafe del receptor | Apagar el radio y comprobar que la Pixhawk lo detecta (`RC_CHANNELS.chancount`=0). |
| 8 | Alimentación de la Pi | La Pi se reinicia al manipular el dron (¿conector de 5 V?). En reposo 4.87–5.11 V, `throttled` 0x0. |
| 9 | Código del Arduino de la plataforma y fotos del montaje | Siguen pendientes desde la entrega 1. |

## 13. Archivos

| Carpeta / archivo | Contenido |
|---|---|
| `parametros/f450_20261111.param` | Todos los parámetros al 11-nov |
| `parametros/cambios_vs_3nov.txt` | Diferencias contra la entrega 1 |
| `parametros/respaldos_de_cambios/` | Valor anterior de cada cambio hecho el 9–11 nov |
| `calibracion_camara/calib.npz` | Calibración de la cámara (sin cambios) |
| `codigo/mav/` | `hover_1m.py` (cam_yaw 180), `hover.sh`, `fc.py`, `pdff.py` |
| `codigo/aruco/` | `pad_aruco.py` (pad anidado), `camstream.py`, `stream_vuelo.py` (video ligero) |
| `codigo/calibracion_pixhawk/` | Acelerómetro de 6 posiciones automático, brújula, nivelación, prueba de motores, vibración por motor, diagnóstico |
| `analisis/` | Scripts con los que salieron los números de este reporte |
| `vuelos/grabador_y_hover.tgz` | Datos de vuelo (sección 9) |
| `bin/214.bin` | Log .bin de muestra |
